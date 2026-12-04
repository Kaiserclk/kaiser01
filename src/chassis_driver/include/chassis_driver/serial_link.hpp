// Copyright 2026 kai01
// 单一串口 I/O 线程: poll() 同时处理收发, 用 pipe 唤醒写方向。
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace chassis_driver
{

/**
 * @brief 独占一个 tty 的收发器。
 *
 * - 只有一个 I/O 线程, 不存在 fd 归属竞争。
 * - 断线(USB 拔出)后按 reconnect_interval 自动重开。
 * - 发送走有界队列, 队列满时丢最旧的帧(控制指令本来就该发最新的)。
 */
class SerialLink
{
public:
  using ByteSink = std::function<void(const uint8_t *, size_t)>;

  SerialLink() = default;
  ~SerialLink();

  SerialLink(const SerialLink &) = delete;
  SerialLink & operator=(const SerialLink &) = delete;

  /** 打开设备并启动 I/O 线程; 返回 false 表示线程没起来(设备可以先不存在)。 */
  bool start(const std::string & port, int baud, ByteSink sink);

  void stop();

  bool connected() const { return connected_.load(); }
  bool send(const std::vector<uint8_t> & frame);

  uint64_t rx_bytes() const { return rx_bytes_.load(); }
  uint64_t tx_bytes() const { return tx_bytes_.load(); }
  uint64_t reconnects() const { return reconnects_.load(); }

private:
  bool openDevice();
  void closeDevice();
  void ioLoop();
  void flushTx();
  void wake();

  std::string port_;
  int baud_ = 1000000;
  ByteSink sink_;

  std::thread io_thread_;
  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::atomic<bool> stop_{false};

  int fd_ = -1;
  int wake_fd_ = -1;
  int wake_write_fd_ = -1;

  std::mutex tx_mutex_;
  std::deque<std::vector<uint8_t>> tx_queue_;

  std::atomic<uint64_t> rx_bytes_{0};
  std::atomic<uint64_t> tx_bytes_{0};
  std::atomic<uint64_t> reconnects_{0};

  static constexpr size_t kMaxTxQueue = 64;
  static constexpr int kReconnectIntervalMs = 500;
};

}  // namespace chassis_driver