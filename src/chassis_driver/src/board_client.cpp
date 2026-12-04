// Copyright 2026 kai01
#include "chassis_driver/board_client.hpp"

#include <chrono>
#include <cstring>

namespace chassis_driver
{
namespace
{
int64_t nowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

uint16_t rdU16(const uint8_t * p) {return static_cast<uint16_t>(p[0] | (p[1] << 8));}
int16_t rdI16(const uint8_t * p) {return static_cast<int16_t>(rdU16(p));}
int32_t rdI32(const uint8_t * p)
{
  return static_cast<int32_t>(
    static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
    (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24));
}
float rdF32(const uint8_t * p)
{
  uint32_t u = static_cast<uint32_t>(
    static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
    (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24));
  float f;
  std::memcpy(&f, &u, sizeof(f));
  return f;
}
}  // namespace

BoardClient::~BoardClient() {stop();}

bool BoardClient::start(const std::string & port, int baud)
{
  proto_parser_init(&parser_);
  return link_.start(
    port, baud, [this](const uint8_t * data, size_t len) {onBytes(data, len);});
}

void BoardClient::stop()
{
  link_.stop();
}

bool BoardClient::sendOnly(uint8_t msg_id, const std::vector<uint8_t> & payload)
{
  uint8_t buf[COMM_FRAME_MAX_PAYLOAD + PROTO_OVERHEAD];
  uint8_t seq = ++seq_;
  uint32_t n = proto_encode(
    buf, sizeof(buf), msg_id, seq,
    payload.empty() ? nullptr : payload.data(),
    static_cast<uint16_t>(payload.size()));
  if (n == 0) {
    return false;
  }
  return link_.send(std::vector<uint8_t>(buf, buf + n));
}

bool BoardClient::request(
  uint8_t msg_id, const std::vector<uint8_t> & payload,
  std::vector<uint8_t> * rsp, int timeout_ms)
{
  std::lock_guard<std::mutex> req_lock(req_mutex_);
  if (!link_.connected()) {
    return false;
  }

  uint8_t buf[COMM_FRAME_MAX_PAYLOAD + PROTO_OVERHEAD];
  uint8_t seq;
  uint32_t n;
  {
    std::lock_guard<std::mutex> lk(pend_mutex_);
    seq = ++seq_;
    pending_id_ = msg_id;
    pending_seq_ = seq;
    pending_ = true;
    pending_rsp_.clear();
  }

  n = proto_encode(
    buf, sizeof(buf), msg_id, seq,
    payload.empty() ? nullptr : payload.data(),
    static_cast<uint16_t>(payload.size()));
  if (n == 0) {
    std::lock_guard<std::mutex> lk(pend_mutex_);
    pending_ = false;
    return false;
  }

  auto t0 = std::chrono::steady_clock::now();
  if (!link_.send(std::vector<uint8_t>(buf, buf + n))) {
    std::lock_guard<std::mutex> lk(pend_mutex_);
    pending_ = false;
    return false;
  }

  bool got = false;
  {
    std::unique_lock<std::mutex> lk(pend_mutex_);
    got = pend_cv_.wait_for(
      lk, std::chrono::milliseconds(timeout_ms), [this] {return !pending_;});
    if (got) {
      if (rsp) {
        *rsp = pending_rsp_;
      }
    } else {
      pending_ = false;
    }
  }

  auto dt = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - t0).count();
  {
    std::lock_guard<std::mutex> lk(stats_mutex_);
    if (got) {
      stats_.last_latency_ms = dt;
      if (dt > stats_.max_latency_ms) {
        stats_.max_latency_ms = dt;
      }
    } else {
      stats_.timeouts++;
    }
  }
  return got && (!rsp || !rsp->empty());
}

void BoardClient::onBytes(const uint8_t * data, size_t len)
{
  for (size_t i = 0; i < len; i++) {
    if (proto_parser_feed(&parser_, data[i])) {
      dispatch(parser_.frame);
    }
  }
}

void BoardClient::dispatch(const proto_frame_t & f)
{
  switch (f.msg_id) {
    case MSG_WHEEL_STREAM:
      decodeWheel(f);
      return;
    case MSG_IMU_STREAM:
      decodeImu(f);
      return;
    case MSG_ARM_STREAM:
      decodeArm(f);
      return;
    case MSG_STATUS_STREAM:
      decodeStatus(f);
      return;
    case MSG_ODOM_STREAM:
      // 固件自己的里程计只作诊断用, 这里不消费
      return;
    default:
      break;
  }

  {
    std::lock_guard<std::mutex> lk(pend_mutex_);
    if (pending_ && f.msg_id == pending_id_ && f.seq == pending_seq_) {
      pending_rsp_.assign(f.payload, f.payload + f.len);
      pending_ = false;
      pend_cv_.notify_all();
    }
  }
}

void BoardClient::decodeWheel(const proto_frame_t & f)
{
  if (f.len < 32) {
    return;
  }
  WheelSample s;
  s.uptime_ms = static_cast<uint32_t>(rdI32(&f.payload[0]));
  s.boot_id = rdU16(&f.payload[4]);
  s.reset_cause = f.payload[6];
  s.flags = f.payload[7];
  for (int i = 0; i < 4; i++) {
    s.ticks[i] = rdI32(&f.payload[8 + i * 4]);
  }
  for (int i = 0; i < 4; i++) {
    s.mm_s[i] = rdI16(&f.payload[24 + i * 2]);
  }
  s.recv_ns = nowNs();
  if (on_wheel) {
    on_wheel(s);
  }
}

void BoardClient::decodeImu(const proto_frame_t & f)
{
  if (f.len < 40) {
    return;
  }
  ImuSample s;
  for (int i = 0; i < 4; i++) {
    s.q[i] = rdF32(&f.payload[i * 4]);
  }
  for (int i = 0; i < 3; i++) {
    s.acc[i] = rdF32(&f.payload[16 + i * 4]);
    s.gyro[i] = rdF32(&f.payload[28 + i * 4]);
  }
  s.recv_ns = nowNs();
  if (on_imu) {
    on_imu(s);
  }
}

void BoardClient::decodeArm(const proto_frame_t & f)
{
  if (f.len < 1) {
    return;
  }
  uint8_t n = f.payload[0];
  if (n > 8 || f.len < static_cast<uint16_t>(1 + n * 3)) {
    return;
  }
  ArmSample s;
  s.n = n;
  for (uint8_t i = 0; i < n; i++) {
    const uint8_t * o = &f.payload[1 + i * 3];
    s.joint[i] = o[0];
    s.deg[i] = static_cast<float>(rdI16(&o[1])) / 10.0f;
  }
  s.recv_ns = nowNs();
  if (on_arm) {
    on_arm(s);
  }
}

void BoardClient::decodeStatus(const proto_frame_t & f)
{
  if (f.len < 6) {
    return;
  }
  StatusSample s;
  s.battery_mv = rdU16(&f.payload[0]);
  s.flags = static_cast<uint32_t>(rdI32(&f.payload[2]));
  s.recv_ns = nowNs();
  if (on_status) {
    on_status(s);
  }
}

LinkStats BoardClient::stats() const
{
  LinkStats out;
  {
    std::lock_guard<std::mutex> lk(stats_mutex_);
    out = stats_;
  }
  out.frames_rx = parser_.stat_ok;
  out.crc_errors = parser_.stat_crc_err;
  out.overflow = parser_.stat_overflow;
  out.rx_bytes = link_.rx_bytes();
  out.tx_bytes = link_.tx_bytes();
  out.reconnects = link_.reconnects();
  return out;
}

}  // namespace chassis_driver