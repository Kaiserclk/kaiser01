// Copyright 2026 kai01
// 板级协议客户端: 帧收发 / 请求-应答 / 流式上报解码。
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "chassis_driver/serial_link.hpp"

extern "C" {
#include "protocol.h"
}

namespace chassis_driver
{

/** 0x84 WHEEL_STREAM: 轮速 + 累计编码器计数 */
struct WheelSample
{
  uint32_t uptime_ms = 0;
  uint16_t boot_id = 0;
  uint8_t reset_cause = 0;
  uint8_t flags = 0;
  int32_t ticks[4] = {0, 0, 0, 0};
  int16_t mm_s[4] = {0, 0, 0, 0};
  int64_t recv_ns = 0;
};

/** 0x80 IMU_STREAM: 四元数(w,x,y,z) + 加速度 m/s^2 + 角速度 rad/s */
struct ImuSample
{
  float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  float acc[3] = {0.0f, 0.0f, 0.0f};
  float gyro[3] = {0.0f, 0.0f, 0.0f};
  int64_t recv_ns = 0;
};

/** 0x83 ARM_STREAM: 关节角(度) */
struct ArmSample
{
  uint8_t n = 0;
  uint8_t joint[8] = {0};
  float deg[8] = {0.0f};
  int64_t recv_ns = 0;
};

/** 0x82 STATUS_STREAM */
struct StatusSample
{
  uint16_t battery_mv = 0;
  uint32_t flags = 0;
  int64_t recv_ns = 0;
};

struct LinkStats
{
  uint32_t frames_rx = 0;
  uint32_t crc_errors = 0;
  uint32_t timeouts = 0;
  uint32_t overflow = 0;
  uint64_t rx_bytes = 0;
  uint64_t tx_bytes = 0;
  uint64_t reconnects = 0;
  double last_latency_ms = 0.0;
  double max_latency_ms = 0.0;
};

class BoardClient
{
public:
  BoardClient() = default;
  ~BoardClient();

  BoardClient(const BoardClient &) = delete;
  BoardClient & operator=(const BoardClient &) = delete;

  bool start(const std::string & port, int baud);
  void stop();

  bool connected() const { return link_.connected(); }

  /** 发一帧并等待同 (msg_id, seq) 的应答。rsp 不含 status 之外的处理。 */
  bool request(
    uint8_t msg_id, const std::vector<uint8_t> & payload,
    std::vector<uint8_t> * rsp, int timeout_ms = 200);

  /** 只发不等(用于周期性的控制指令)。 */
  bool sendOnly(uint8_t msg_id, const std::vector<uint8_t> & payload);

  // 回调在 I/O 线程里执行, 实现必须是非阻塞的。
  std::function<void(const WheelSample &)> on_wheel;
  std::function<void(const ImuSample &)> on_imu;
  std::function<void(const ArmSample &)> on_arm;
  std::function<void(const StatusSample &)> on_status;

  LinkStats stats() const;

private:
  void onBytes(const uint8_t * data, size_t len);
  void dispatch(const proto_frame_t & f);
  void decodeWheel(const proto_frame_t & f);
  void decodeImu(const proto_frame_t & f);
  void decodeArm(const proto_frame_t & f);
  void decodeStatus(const proto_frame_t & f);

  SerialLink link_;
  proto_parser_t parser_ {};

  mutable std::mutex req_mutex_;     // 串行化请求-应答事务
  std::mutex pend_mutex_;
  std::condition_variable pend_cv_;
  bool pending_ = false;
  uint8_t pending_id_ = 0;
  uint8_t pending_seq_ = 0;
  std::vector<uint8_t> pending_rsp_;
  uint8_t seq_ = 0;

  mutable std::mutex stats_mutex_;
  LinkStats stats_;
};

}  // namespace chassis_driver