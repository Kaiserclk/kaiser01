// Copyright 2026 kai01
#include "chassis_driver/serial_link.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace chassis_driver
{
namespace
{

speed_t toSpeed(int baud)
{
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 2000000: return B2000000;
    default: return B1000000;
  }
}

}  // namespace

SerialLink::~SerialLink() {stop();}

bool SerialLink::start(const std::string & port, int baud, ByteSink sink)
{
  if (running_.load()) {
    return false;
  }
  port_ = port;
  baud_ = baud;
  sink_ = std::move(sink);

  int pipefd[2] = {-1, -1};
  if (::pipe(pipefd) != 0) {
    return false;
  }
  wake_fd_ = pipefd[0];
  // 让写端不阻塞(队列已由 tx_queue_ 限长)
  ::fcntl(wake_fd_, F_SETFL, ::fcntl(wake_fd_, F_GETFL, 0) | O_NONBLOCK);
  int write_fd = pipefd[1];
  ::fcntl(write_fd, F_SETFL, ::fcntl(write_fd, F_GETFL, 0) | O_NONBLOCK);
  // 把写端塞进 tx 队列对象外部管理: 用 wake_fd_ 的写端存在成员里不方便, 直接
  // 复用 wake_fd_ 的写端编号(通过 dup 保存)。
  wake_write_fd_ = write_fd;

  stop_.store(false);
  running_.store(true);
  io_thread_ = std::thread(&SerialLink::ioLoop, this);
  return true;
}

void SerialLink::stop()
{
  if (!running_.exchange(false)) {
    return;
  }
  stop_.store(true);
  wake();
  if (io_thread_.joinable()) {
    io_thread_.join();
  }
  closeDevice();
  if (wake_fd_ >= 0) {
    ::close(wake_fd_);
    wake_fd_ = -1;
  }
  if (wake_write_fd_ >= 0) {
    ::close(wake_write_fd_);
    wake_write_fd_ = -1;
  }
  connected_.store(false);
}

bool SerialLink::openDevice()
{
  int fd = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    return false;
  }

  termios tio {};
  if (::tcgetattr(fd, &tio) != 0) {
    ::close(fd);
    return false;
  }
  ::cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~CRTSCTS;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  speed_t sp = toSpeed(baud_);
  ::cfsetispeed(&tio, sp);
  ::cfsetospeed(&tio, sp);
  if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
    ::close(fd);
    return false;
  }
  ::tcflush(fd, TCIOFLUSH);

  fd_ = fd;
  connected_.store(true);
  reconnects_.fetch_add(1);
  return true;
}

void SerialLink::closeDevice()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  connected_.store(false);
}

void SerialLink::wake()
{
  if (wake_write_fd_ >= 0) {
    uint8_t b = 1;
    ssize_t n = ::write(wake_write_fd_, &b, 1);
    (void)n;
  }
}

bool SerialLink::send(const std::vector<uint8_t> & frame)
{
  if (frame.empty()) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lk(tx_mutex_);
    if (tx_queue_.size() >= kMaxTxQueue) {
      tx_queue_.pop_front();
    }
    tx_queue_.push_back(frame);
  }
  wake();
  return true;
}

void SerialLink::ioLoop()
{
  std::vector<uint8_t> buf(4096);
  auto last_open_attempt = std::chrono::steady_clock::now() -
    std::chrono::milliseconds(kReconnectIntervalMs);

  while (!stop_.load()) {
    if (fd_ < 0) {
      auto now = std::chrono::steady_clock::now();
      if (now - last_open_attempt >=
        std::chrono::milliseconds(kReconnectIntervalMs))
      {
        last_open_attempt = now;
        (void)openDevice();
      }
    }

    pollfd fds[2];
    nfds_t nfds = 0;
    fds[nfds].fd = wake_fd_;
    fds[nfds].events = POLLIN;
    fds[nfds].revents = 0;
    nfds++;
    if (fd_ >= 0) {
      fds[nfds].fd = fd_;
      fds[nfds].events = POLLIN;
      fds[nfds].revents = 0;
      nfds++;
    }

    int timeout = (fd_ >= 0) ? 100 : 100;
    int rc = ::poll(fds, nfds, timeout);
    if (rc < 0) {
      if (errno == EINTR) {
        continue;
      }
      break;
    }

    bool wakeup = false;
    for (nfds_t i = 0; i < nfds; i++) {
      if (fds[i].revents & POLLIN) {
        if (fds[i].fd == wake_fd_) {
          wakeup = true;
        } else if (fds[i].fd == fd_) {
          ssize_t n = ::read(fd_, buf.data(), buf.size());
          if (n > 0) {
            rx_bytes_.fetch_add(static_cast<uint64_t>(n));
            if (sink_) {
              sink_(buf.data(), static_cast<size_t>(n));
            }
          } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
            closeDevice();
          }
        }
      }
      if (fds[i].revents & (POLLERR | POLLHUP | POLLNVAL)) {
        if (fds[i].fd == fd_) {
          closeDevice();
        }
      }
    }

    if (wakeup) {
      uint8_t tmp[64];
      while (::read(wake_fd_, tmp, sizeof(tmp)) > 0) {
      }
    }

    if (fd_ >= 0) {
      flushTx();
    }
  }
}

void SerialLink::flushTx()
{
  for (;;) {
    std::vector<uint8_t> frame;
    {
      std::lock_guard<std::mutex> lk(tx_mutex_);
      if (tx_queue_.empty()) {
        return;
      }
      frame = std::move(tx_queue_.front());
      tx_queue_.pop_front();
    }

    size_t off = 0;
    while (off < frame.size()) {
      ssize_t n = ::write(fd_, frame.data() + off, frame.size() - off);
      if (n > 0) {
        off += static_cast<size_t>(n);
        tx_bytes_.fetch_add(static_cast<uint64_t>(n));
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        pollfd p {fd_, POLLOUT, 0};
        if (::poll(&p, 1, 20) <= 0) {
          break;            // 写不进去就丢掉这一帧, 下次重新来
        }
        continue;
      }
      if (n < 0 && errno == EINTR) {
        continue;
      }
      closeDevice();
      return;
    }
  }
}

}  // namespace chassis_driver