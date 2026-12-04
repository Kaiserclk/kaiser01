// Copyright 2026 kai01
#include "chassis_driver/chassis_driver_node.hpp"

#include <builtin_interfaces/msg/duration.hpp>

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>

#include <cstdio>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <cstring>
#include <functional>
#include <thread>
#include <utility>

namespace chassis_driver
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

/** 单帧内单个轮子的最大计数变化(约 0.23 m), 超过认为是跳变/复位。 */
constexpr int64_t kMaxTicksStep = 3000;
constexpr double kMaxDt = 0.5;

double toSec(const builtin_interfaces::msg::Duration & d)
{
  return static_cast<double>(d.sec) + static_cast<double>(d.nanosec) * 1e-9;
}

const char * statusName(int code)
{
  switch (code) {
    case PROTO_OK: return "OK";
    case PROTO_ERR_UNKNOWN_MSG: return "UNKNOWN_MSG";
    case PROTO_ERR_BAD_LENGTH: return "BAD_LENGTH";
    case PROTO_ERR_BAD_PARAM: return "BAD_PARAM";
    case PROTO_ERR_MOTOR_DISABLED: return "MOTOR_DISABLED";
    case PROTO_ERR_TIMEOUT: return "TIMEOUT";
    case PROTO_ERR_BUSY: return "BUSY";
    case PROTO_ERR_NOT_READY: return "NOT_READY";
    case PROTO_ERR_CRC: return "CRC";
    case PROTO_ERR_INTERNAL: return "INTERNAL";
    default: return "?";
  }
}

/** 把 status.flags 翻成人话, 方便看日志时不用再查协议表 */
std::string flagsToString(uint32_t f)
{
  static const struct {uint32_t bit; const char * name;} kFlags[] = {
    {FLAG_MOTOR_ENABLED, "MOTOR_ENABLED"},
    {FLAG_MOTOR_FAULT, "MOTOR_FAULT"},
    {FLAG_COMM_TIMEOUT, "COMM_TIMEOUT"},
    {FLAG_EMERGENCY, "EMERGENCY"},
    {FLAG_BATT_LOW, "BATT_LOW"},
    {FLAG_BATT_CRITICAL, "BATT_CRITICAL"},
    {FLAG_HW_EN_SWITCH, "HW_EN_SWITCH"},
    {FLAG_IMU_OK, "IMU_OK"},
    {FLAG_IMU_CALIBRATED, "IMU_CALIBRATED"},
    {FLAG_SERVO_BUSY, "SERVO_BUSY"},
    {FLAG_LCD_OK, "LCD_OK"},
    {FLAG_IMU_DMP, "IMU_DMP"},
  };
  std::string out;
  for (const auto & e : kFlags) {
    if (f & e.bit) {
      if (!out.empty()) {
        out += "|";
      }
      out += e.name;
    }
  }
  return out.empty() ? "(none)" : out;
}

}  // namespace

ChassisDriverNode::ChassisDriverNode()
: rclcpp::Node("chassis_driver")
{
  declareParameters();
  readParameters();
  logConfig();

  // 用 reliable: 100 Hz 的 40 字节在本机 DDS 上毫无压力, 而且 reliable 发布者
  // 同时兼容 reliable/best_effort 订阅者(反过来不行, robot_localization 用的是
  // 默认 reliable QoS, best_effort 会让它一条数据都收不到)。
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", rclcpp::QoS(10));
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom_raw", rclcpp::QoS(10));
  joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::QoS(10));
  battery_pub_ = create_publisher<sensor_msgs::msg::BatteryState>("battery_state", rclcpp::QoS(5));
  diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(5));

  if (publish_odom_tf_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  if (use_stamped_vel_) {
    twist_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      cmd_vel_topic_, rclcpp::QoS(10),
      std::bind(&ChassisDriverNode::onTwistStamped, this, std::placeholders::_1));
  } else {
    twist_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(10),
      std::bind(&ChassisDriverNode::onTwist, this, std::placeholders::_1));
  }

  if (arm_enabled_) {
    arm_cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      arm_cmd_topic_, rclcpp::QoS(10),
      std::bind(&ChassisDriverNode::onArmJointCommand, this, std::placeholders::_1));
  }

  board_.on_wheel = [this](const WheelSample & s) {onWheel(s);};
  board_.on_imu = [this](const ImuSample & s) {onImu(s);};
  board_.on_arm = [this](const ArmSample & s) {onArm(s);};
  board_.on_status = [this](const StatusSample & s) {onStatus(s);};

  if (arm_enabled_) {
    arm_action_ = rclcpp_action::create_server<FollowJointTrajectory>(
      this, arm_action_name_,
      std::bind(
        &ChassisDriverNode::handleGoal, this, std::placeholders::_1,
        std::placeholders::_2),
      std::bind(&ChassisDriverNode::handleCancel, this, std::placeholders::_1),
      std::bind(&ChassisDriverNode::handleAccepted, this, std::placeholders::_1));
  }

  srv_motors_enable_ = create_service<std_srvs::srv::SetBool>(
    "~/motors_enable",
    std::bind(
      &ChassisDriverNode::srvMotorsEnable, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_arm_torque_ = create_service<std_srvs::srv::SetBool>(
    "~/arm/torque",
    std::bind(
      &ChassisDriverNode::srvArmTorque, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_clear_fault_ = create_service<std_srvs::srv::Trigger>(
    "~/clear_fault",
    std::bind(
      &ChassisDriverNode::srvClearFault, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_emergency_ = create_service<std_srvs::srv::Trigger>(
    "~/emergency_stop",
    std::bind(
      &ChassisDriverNode::srvEmergencyStop, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_reset_odom_ = create_service<std_srvs::srv::Trigger>(
    "~/reset_odom",
    std::bind(
      &ChassisDriverNode::srvResetOdom, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_arm_read_ = create_service<std_srvs::srv::Trigger>(
    "~/arm/read",
    std::bind(
      &ChassisDriverNode::srvArmRead, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_arm_defaults_ = create_service<std_srvs::srv::Trigger>(
    "~/arm/defaults",
    std::bind(
      &ChassisDriverNode::srvArmDefaults, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_imu_calibrate_ = create_service<std_srvs::srv::Trigger>(
    "~/imu/calibrate",
    std::bind(
      &ChassisDriverNode::srvImuCalibrate, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_arm_config_ = create_service<ArmJointConfig>(
    "~/arm/config",
    std::bind(
      &ChassisDriverNode::srvArmConfig, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_arm_config_status_ = create_service<ArmConfigStatus>(
    "~/arm/config_status",
    std::bind(
      &ChassisDriverNode::srvArmConfigStatus, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_arm_raw_ = create_service<ArmJointRaw>(
    "~/arm/raw",
    std::bind(
      &ChassisDriverNode::srvArmRaw, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_arm_set_zero_ = create_service<ArmSetZero>(
    "~/arm/set_zero",
    std::bind(
      &ChassisDriverNode::srvArmSetZero, this, std::placeholders::_1,
      std::placeholders::_2));
  srv_arm_zero_ = create_service<ArmZero>(
    "~/arm/zero",
    std::bind(
      &ChassisDriverNode::srvArmZero, this, std::placeholders::_1,
      std::placeholders::_2));

  cmd_timer_ = create_wall_timer(
    std::chrono::milliseconds(static_cast<int>(1000.0 / cmd_vel_rate_)),
    std::bind(&ChassisDriverNode::tickCmdVel, this));
  joint_timer_ = create_wall_timer(
    std::chrono::milliseconds(static_cast<int>(1000.0 / joint_states_rate_)),
    std::bind(&ChassisDriverNode::tickJointState, this));
  slow_timer_ = create_wall_timer(std::chrono::seconds(1),
    std::bind(&ChassisDriverNode::tickSlow, this));
  host_ip_timer_ = create_wall_timer(
    std::chrono::milliseconds(static_cast<int>(host_ip_period_s_ * 1000.0)),
    std::bind(&ChassisDriverNode::sendHostIp, this));

  // 等节点完全构造好再碰串口
  startup_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
        startup_timer_->cancel();
        startup();
      });
}

ChassisDriverNode::~ChassisDriverNode()
{
  shutting_down_.store(true);
  board_.stop();
  std::vector<std::thread> threads;
  {
    std::lock_guard<std::mutex> lk(goal_threads_mutex_);
    threads.swap(goal_threads_);
  }
  for (auto & t : threads) {
    if (t.joinable()) {
      t.join();
    }
  }
}

// ============================ 参数 ============================
void ChassisDriverNode::declareParameters()
{
  declare_parameter<std::string>("port", "/dev/rrc_uart");
  declare_parameter<int>("baud", 1000000);

  declare_parameter<std::string>("odom_frame", "odom");
  declare_parameter<std::string>("base_frame", "base_footprint");
  declare_parameter<std::string>("imu_frame", "imu_link");
  declare_parameter<bool>("publish_odom_tf", false);
  declare_parameter<bool>("imu_remove_gravity", false);
  // DMP 四元数在 MPU 芯片系(倒装): yaw 与车体系反号, roll/pitch 也在翻转系。
  // true(默认): 只保留 yaw(取反) 重新发布, roll/pitch 置 0 —— 供 EKF imu0 姿态融合使用。
  declare_parameter<bool>("imu_fix_orientation", true);

  // ---- 移动/静止方差切换(2026-12-03): 三通道同切 ----
  // 静止时: 轮式 twist 方差钉到极小(静止时速度是精确 0) + IMU yaw 方差放到极大
  // (撤掉漂移中的 DMP 锚) + 陀螺方差放大(撤掉温漂零偏) → EKF 航向完全冻结, 静止零漂。
  // 运动时恢复正常值(陀螺主导旋转)。代价: 恢复运动瞬间, 停车期间累积的 DMP 漂移
  // 会一次性回摆进入航向(总量与不切换相同, 只是入场时间不同)。
  declare_parameter<bool>("variance_switch", false);
  declare_parameter<int>("static_frames", 25);          // 连续多少帧(100 Hz)判静止, 25=250 ms
  declare_parameter<double>("static_ramp_s", 0.5);      // 切换渐变时间
  declare_parameter<double>("static_wheel_twist_var", 1.0e-6);
  declare_parameter<double>("static_gyro_var", 0.05);
  declare_parameter<double>("static_imu_yaw_var", 1.0e9);

  declare_parameter<double>("wheel_radius", 0.04825);
  declare_parameter<double>("wheel_separation_x", 0.195);
  declare_parameter<double>("wheel_separation_y", 0.2242);
  declare_parameter<double>("wheel_ticks_per_rev", 3960.0);
  declare_parameter<double>("wheel_linear_scale", 1.0);
  declare_parameter<std::vector<int64_t>>(
    "wheel_role_to_motor", std::vector<int64_t> {0, 2, 1, 3});
  declare_parameter<std::vector<double>>(
    "wheel_sign", std::vector<double> {1.0, 1.0, 1.0, 1.0});
  declare_parameter<std::vector<std::string>>(
    "wheel_joint_names", std::vector<std::string> {
      "wheel_left_front_joint", "wheel_right_front_joint",
      "wheel_left_back_joint", "wheel_right_back_joint"});

  declare_parameter<bool>("arm_enabled", true);
  declare_parameter<bool>("arm_torque_on_start", true);
  declare_parameter<std::vector<std::string>>(
    "arm_joint_names", std::vector<std::string> {
      "arm_joint1", "arm_joint2", "arm_joint3",
      "arm_joint4", "arm_joint5", "arm_joint6"});
  declare_parameter<std::vector<double>>(
    "arm_min_deg", std::vector<double> {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  declare_parameter<std::vector<double>>(
    "arm_max_deg", std::vector<double> {240.0, 240.0, 240.0, 240.0, 240.0, 240.0});
  declare_parameter<std::string>(
    "arm_action_name", "arm_controller/follow_joint_trajectory");

  declare_parameter<bool>("zero.arm_invert", false);
  declare_parameter<double>("zero.arm_span_deg", 240.0);
  declare_parameter<double>("zero.gripper_span_deg", 90.0);
  declare_parameter<double>("zero.gripper_raw_travel", 375.0);
  declare_parameter<bool>("zero.gripper_invert", false);
  declare_parameter<bool>("zero.dry_run", false);

  declare_parameter<std::string>("arm_cmd_topic", "arm_joint_command");
  declare_parameter<double>("arm_cmd_speed_dps", 30.0);
  declare_parameter<bool>("arm_init_on_start", true);
  declare_parameter<std::vector<double>>(
    "arm_init_pose_deg", std::vector<double> {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  declare_parameter<double>("arm_init_speed_dps", 30.0);
  declare_parameter<std::string>("host_ip", "");
  declare_parameter<double>("host_ip_period", 60.0);

  declare_parameter<std::string>("cmd_vel_topic", "cmd_vel");
  declare_parameter<bool>("use_stamped_vel", false);
  declare_parameter<double>("cmd_vel_timeout", 0.5);
  declare_parameter<double>("max_vx", 0.8);
  declare_parameter<double>("max_vy", 0.8);
  declare_parameter<double>("max_wz", 4.0);
  declare_parameter<double>("cmd_vel_rate", 20.0);
  declare_parameter<double>("joint_states_rate", 20.0);

  declare_parameter<int>("motor_timeout_ms", 500);
  declare_parameter<int>("stream_imu_hz", 100);
  declare_parameter<int>("stream_wheel_hz", 100);
  declare_parameter<int>("stream_arm_hz", 50);
  declare_parameter<int>("stream_status_hz", 10);
  declare_parameter<int>("arm_scan_hz", 10);
  declare_parameter<int>("request_timeout_ms", 200);
}

void ChassisDriverNode::readParameters()
{
  port_ = get_parameter("port").as_string();
  baud_ = get_parameter("baud").as_int();

  odom_frame_ = get_parameter("odom_frame").as_string();
  base_frame_ = get_parameter("base_frame").as_string();
  imu_frame_ = get_parameter("imu_frame").as_string();
  publish_odom_tf_ = get_parameter("publish_odom_tf").as_bool();
  imu_remove_gravity_ = get_parameter("imu_remove_gravity").as_bool();
  imu_fix_orientation_ = get_parameter("imu_fix_orientation").as_bool();
  variance_switch_ = get_parameter("variance_switch").as_bool();
  static_frames_ = static_cast<int>(get_parameter("static_frames").as_int());
  static_ramp_s_ = get_parameter("static_ramp_s").as_double();
  static_wheel_twist_var_ = get_parameter("static_wheel_twist_var").as_double();
  static_gyro_var_ = get_parameter("static_gyro_var").as_double();
  static_imu_yaw_var_ = get_parameter("static_imu_yaw_var").as_double();

  wheel_radius_ = get_parameter("wheel_radius").as_double();
  wheel_sep_x_ = get_parameter("wheel_separation_x").as_double();
  wheel_sep_y_ = get_parameter("wheel_separation_y").as_double();
  wheel_ticks_per_rev_ = get_parameter("wheel_ticks_per_rev").as_double();
  linear_scale_ = get_parameter("wheel_linear_scale").as_double();
  wheel_role_to_motor_ = get_parameter("wheel_role_to_motor").as_integer_array();
  wheel_sign_ = get_parameter("wheel_sign").as_double_array();
  wheel_joint_names_ = get_parameter("wheel_joint_names").as_string_array();

  arm_enabled_ = get_parameter("arm_enabled").as_bool();
  arm_torque_on_start_ = get_parameter("arm_torque_on_start").as_bool();
  arm_joint_names_ = get_parameter("arm_joint_names").as_string_array();
  arm_min_deg_ = get_parameter("arm_min_deg").as_double_array();
  arm_max_deg_ = get_parameter("arm_max_deg").as_double_array();
  arm_action_name_ = get_parameter("arm_action_name").as_string();

  arm_cmd_topic_ = get_parameter("arm_cmd_topic").as_string();
  arm_cmd_speed_dps_ = get_parameter("arm_cmd_speed_dps").as_double();
  arm_init_on_start_ = get_parameter("arm_init_on_start").as_bool();
  arm_init_pose_deg_ = get_parameter("arm_init_pose_deg").as_double_array();
  arm_init_speed_dps_ = get_parameter("arm_init_speed_dps").as_double();
  host_ip_param_ = get_parameter("host_ip").as_string();
  host_ip_period_s_ = std::max(5.0, get_parameter("host_ip_period").as_double());

  cmd_vel_topic_ = get_parameter("cmd_vel_topic").as_string();
  use_stamped_vel_ = get_parameter("use_stamped_vel").as_bool();
  cmd_vel_timeout_ = get_parameter("cmd_vel_timeout").as_double();
  max_vx_ = get_parameter("max_vx").as_double();
  max_vy_ = get_parameter("max_vy").as_double();
  max_wz_ = get_parameter("max_wz").as_double();
  cmd_vel_rate_ = std::max(1.0, get_parameter("cmd_vel_rate").as_double());
  joint_states_rate_ = std::max(1.0, get_parameter("joint_states_rate").as_double());

  motor_timeout_ms_ = static_cast<int>(get_parameter("motor_timeout_ms").as_int());
  stream_imu_hz_ = static_cast<int>(get_parameter("stream_imu_hz").as_int());
  stream_wheel_hz_ = static_cast<int>(get_parameter("stream_wheel_hz").as_int());
  stream_arm_hz_ = static_cast<int>(get_parameter("stream_arm_hz").as_int());
  stream_status_hz_ = static_cast<int>(get_parameter("stream_status_hz").as_int());
  arm_scan_hz_ = static_cast<int>(get_parameter("arm_scan_hz").as_int());
  request_timeout_ms_ = static_cast<int>(get_parameter("request_timeout_ms").as_int());

  // 参数数量对不上时补齐/截断, 避免后面越界
  if (wheel_role_to_motor_.size() != 4) {
    RCLCPP_WARN(
      get_logger(), "wheel_role_to_motor 长度应为 4, 实际 %zu, 使用默认 {0,2,1,3}",
      wheel_role_to_motor_.size());
    wheel_role_to_motor_ = {0, 2, 1, 3};
  }
  if (wheel_sign_.size() != 4) {
    wheel_sign_.assign(4, 1.0);
  }
  if (wheel_joint_names_.size() != 4) {
    wheel_joint_names_ = {
      "wheel_left_front_joint", "wheel_right_front_joint",
      "wheel_left_back_joint", "wheel_right_back_joint"};
  }
  const size_t n = arm_joint_names_.size();
  arm_min_deg_.resize(n, 0.0);
  arm_max_deg_.resize(n, 240.0);
  arm_index_.clear();
  for (size_t i = 0; i < n; i++) {
    arm_index_[arm_joint_names_[i]] = static_cast<uint8_t>(i);
  }
  // 初始化姿态长度对齐关节数: 不足补 0, 超出截断
  arm_init_pose_deg_.resize(n, 0.0);
}

void ChassisDriverNode::logConfig() const
{
  RCLCPP_INFO(
    get_logger(), "串口 %s @ %d, 车轮 r=%.4f m, sep=(%.3f, %.3f) m",
    port_.c_str(), baud_, wheel_radius_, wheel_sep_x_, wheel_sep_y_);
  RCLCPP_INFO(
    get_logger(), "里程计 %s -> %s, TF %s",
    odom_frame_.c_str(), base_frame_.c_str(), publish_odom_tf_ ? "开启" : "关闭(EKF 拥有)");
  RCLCPP_INFO(
    get_logger(), "机械臂 %s, %zu 关节, action=%s", arm_enabled_ ? "启用" : "禁用",
    arm_joint_names_.size(), arm_action_name_.c_str());
}

// ============================ 启动 ============================
bool ChassisDriverNode::waitConnected(int timeout_ms)
{
  auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    if (board_.connected()) {
      return true;
    }
    if (!rclcpp::ok()) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return board_.connected();
}

void ChassisDriverNode::startup()
{
  if (!board_.start(port_, baud_)) {
    RCLCPP_ERROR(get_logger(), "无法启动串口线程: %s", port_.c_str());
    return;
  }
  if (!waitConnected(3000)) {
    RCLCPP_WARN(
      get_logger(), "串口 %s 暂未就绪, 后台每 0.5 s 重试 (插上板子即可)", port_.c_str());
    return;
  }
  RCLCPP_INFO(get_logger(), "串口已连接");

  configureStreams();
  sendHostIp();
  if (arm_enabled_) {
    loadArmConfig();
  }

  // 固件版本
  std::vector<uint8_t> rsp;
  if (board_.request(MSG_GET_INFO, {}, &rsp, request_timeout_ms_) && rsp.size() >= 12) {
    fw_version_ = static_cast<uint32_t>(rsp[1] | (rsp[2] << 8));
    fw_name_.assign(reinterpret_cast<const char *>(&rsp[4]), 7);
    while (!fw_name_.empty() && (fw_name_.back() == '\0' || fw_name_.back() == ' ')) {
      fw_name_.pop_back();
    }
    RCLCPP_INFO(
      get_logger(), "固件 %s v%u.%u, 硬件 v%u", fw_name_.c_str(),
      fw_version_ >> 8, fw_version_ & 0xFF, rsp[3]);
  } else {
    RCLCPP_WARN(get_logger(), "读取固件信息失败");
  }

  // 固件上电即使能, 运动不再需要使能指令。这里仍显式发一次 enable(true):
  // 一是把通信超时配置成 motor_timeout_ms_, 二是清掉可能锁存的故障并对齐状态。
  if (!setMotorsEnabled(true)) {
    RCLCPP_WARN(get_logger(), "电机使能/超时配置失败 (检查串口与固件)");
  }

  if (arm_enabled_ && (arm_torque_on_start_ || arm_init_on_start_)) {
    if (!setArmTorque(true)) {
      RCLCPP_WARN(get_logger(), "机械臂上扭矩失败");
    }
  }
  if (arm_enabled_ && arm_init_on_start_) {
    moveArmToInitPose();
  }
}

void ChassisDriverNode::configureStreams()
{
  // u8 imu_hz, u8 odom_hz, u8 stat_hz, u8 wheel_hz, u8 arm_hz, u8 scan_hz
  std::vector<uint8_t> p {
    static_cast<uint8_t>(stream_imu_hz_),
    static_cast<uint8_t>(0),                       // 固件里程计不消费
    static_cast<uint8_t>(stream_status_hz_),
    static_cast<uint8_t>(stream_wheel_hz_),
    static_cast<uint8_t>(arm_enabled_ ? stream_arm_hz_ : 0),
    static_cast<uint8_t>(arm_enabled_ ? arm_scan_hz_ : 0),
  };
  std::vector<uint8_t> rsp;
  if (board_.request(MSG_SET_STREAM, p, &rsp, request_timeout_ms_) && !rsp.empty() &&
    rsp[0] == PROTO_OK)
  {
    RCLCPP_INFO(
      get_logger(), "流已配置: imu %d Hz, wheel %d Hz, arm %d Hz, status %d Hz, scan %d Hz",
      stream_imu_hz_, stream_wheel_hz_, stream_arm_hz_, stream_status_hz_, arm_scan_hz_);
    streams_configured_.store(true);
  } else {
    RCLCPP_ERROR(get_logger(), "配置上报流失败");
  }
}

bool ChassisDriverNode::setMotorsEnabled(bool on)
{
  if (on) {
    // 通信超时/飞车/急停造成的故障是锁存的, 不清掉 0x70 也开不起来
    std::vector<uint8_t> scratch;
    (void)board_.request(MSG_CLEAR_FAULT, {}, &scratch, request_timeout_ms_);
  }
  std::vector<uint8_t> p {
    static_cast<uint8_t>(on ? 1 : 0),
    static_cast<uint8_t>(motor_timeout_ms_ & 0xFF),
    static_cast<uint8_t>((motor_timeout_ms_ >> 8) & 0xFF),
  };
  std::vector<uint8_t> rsp;
  if (!board_.request(MSG_MOTOR_ENABLE, p, &rsp, request_timeout_ms_) || rsp.empty() ||
    rsp[0] != PROTO_OK)
  {
    return false;
  }
  motors_enabled_.store(on);
  motor_disabled_hits_.store(0);
  if (on) {
    RCLCPP_INFO(get_logger(), "电机已使能, 通信超时 %d ms", motor_timeout_ms_);
  } else {
    RCLCPP_INFO(get_logger(), "电机已关闭");
    std::lock_guard<std::mutex> lk(cmd_mutex_);
    has_cmd_ = false;
    cmd_vx_ = cmd_vy_ = cmd_wz_ = 0.0;
    board_.sendOnly(MSG_SET_VELOCITY, std::vector<uint8_t>(6, 0));
  }
  return true;
}

bool ChassisDriverNode::setArmTorque(bool on)
{
  std::vector<uint8_t> p {static_cast<uint8_t>(on ? 1 : 0)};
  std::vector<uint8_t> rsp;
  bool ok = board_.request(MSG_ARM_TORQUE, p, &rsp, request_timeout_ms_) && !rsp.empty() &&
    rsp[0] == PROTO_OK;
  RCLCPP_INFO(get_logger(), "机械臂%s扭矩 %s", on ? "上" : "掉", ok ? "成功" : "失败");
  return ok;
}

bool ChassisDriverNode::moveArmToInitPose()
{
  if (!arm_enabled_ || arm_init_pose_deg_.empty()) {
    return false;
  }
  if (arm_action_busy_.load()) {
    RCLCPP_WARN(get_logger(), "轨迹执行中, 跳过初始化姿态");
    return false;
  }
  const size_t n = std::min(arm_init_pose_deg_.size(), arm_joint_names_.size());
  const double speed = clampd(arm_init_speed_dps_, 1.0, 1000.0);
  // MSG_ARM_MOVE 载荷: n, 然后 n×{u8 joint, i16 deg×10, u16 speed_dps×10}
  std::vector<uint8_t> payload(1 + n * 5, 0);
  payload[0] = static_cast<uint8_t>(n);
  for (size_t i = 0; i < n; i++) {
    double deg = arm_init_pose_deg_[i];
    if (i < arm_min_deg_.size()) {
      deg = clampd(deg, arm_min_deg_[i], arm_max_deg_[i]);
    }
    uint8_t * o = &payload[1 + i * 5];
    o[0] = static_cast<uint8_t>(i);
    wr_i16(&o[1], static_cast<int16_t>(std::lround(deg * 10.0)));
    wr_u16(&o[3], static_cast<uint16_t>(std::lround(speed * 10.0)));
  }
  std::vector<uint8_t> rsp;
  if (!board_.request(MSG_ARM_MOVE, payload, &rsp, request_timeout_ms_) || rsp.empty() ||
    rsp[0] != PROTO_OK)
  {
    RCLCPP_WARN(
      get_logger(), "初始化姿态下发失败 (%s)", rsp.empty() ? "无应答" : statusName(rsp[0]));
    return false;
  }
  RCLCPP_INFO(get_logger(), "机械臂运动到初始化姿态 (%zu 关节, %.1f°/s)", n, speed);
  return true;
}

// ============================ 上位机 IP (OLED 首页) ============================
std::string ChassisDriverNode::resolveHostIp() const
{
  if (!host_ip_param_.empty()) {
    return host_ip_param_;
  }

  // 优先取默认路由所在网口, 这样多网卡(docker/wifi/有线)时不会显示错
  std::string want_iface;
  FILE * f = std::fopen("/proc/net/route", "r");
  if (f != nullptr) {
    char line[256];
    (void)std::fgets(line, sizeof(line), f);        // 跳过表头
    while (std::fgets(line, sizeof(line), f)) {
      char name[64] = {0};
      unsigned long dest = 1;
      unsigned long gw = 0;
      unsigned flags = 0;
      if (std::sscanf(line, "%63s %lx %lx %x", name, &dest, &gw, &flags) == 4 && dest == 0) {
        want_iface = name;
        break;
      }
    }
    std::fclose(f);
  }

  struct ifaddrs * ifs = nullptr;
  if (::getifaddrs(&ifs) != 0) {
    return std::string();
  }
  std::string hit;
  std::string fallback;
  for (struct ifaddrs * it = ifs; it != nullptr; it = it->ifa_next) {
    if (it->ifa_addr == nullptr || it->ifa_addr->sa_family != AF_INET) {
      continue;
    }
    if (!(it->ifa_flags & IFF_UP) || (it->ifa_flags & IFF_LOOPBACK)) {
      continue;
    }
    const std::string name = it->ifa_name;
    char buf[INET_ADDRSTRLEN] = {0};
    auto * sin = reinterpret_cast<struct sockaddr_in *>(it->ifa_addr);
    if (::inet_ntop(AF_INET, &sin->sin_addr, buf, sizeof(buf)) == nullptr) {
      continue;
    }
    if (name == want_iface) {
      hit = buf;
      break;
    }
    const bool virtual_iface = name.rfind("docker", 0) == 0 || name.rfind("veth", 0) == 0 ||
      name.rfind("br-", 0) == 0 || name.rfind("virbr", 0) == 0;
    if (!virtual_iface && fallback.empty()) {
      fallback = buf;
    }
  }
  ::freeifaddrs(ifs);
  return hit.empty() ? fallback : hit;
}

void ChassisDriverNode::sendHostIp()
{
  if (shutting_down_.load() || !board_.connected()) {
    return;
  }
  const std::string ip = resolveHostIp();
  if (ip.empty()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 60000, "找不到本机 IPv4 地址, OLED 无法显示 IP");
    return;
  }
  if (ip.size() > 15) {
    return;
  }
  std::vector<uint8_t> payload(ip.begin(), ip.end());
  std::vector<uint8_t> rsp;
  if (board_.request(MSG_SET_HOST_IP, payload, &rsp, request_timeout_ms_) && !rsp.empty() &&
    rsp[0] == PROTO_OK)
  {
    if (ip != host_ip_) {
      RCLCPP_INFO(get_logger(), "OLED 首页 IP: %s", ip.c_str());
    }
    host_ip_ = ip;
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000, "0x13 设置 IP 失败");
  }
}

// ============================ 板级回调 ============================
rclcpp::Time ChassisDriverNode::fwStamp(int64_t recv_ns) const
{
  // 用主机收到时刻。固件的 uptime 不是 epoch 时间, 只能用来算 dt(在 onWheel 里),
  // 不能直接当 stamp, 否则下游会看到 1970 年的时间戳。
  return rclcpp::Time(recv_ns);
}

void ChassisDriverNode::resetOdometryLocked(const WheelSample * s)
{
  x_ = y_ = yaw_ = 0.0;
  if (s) {
    for (int i = 0; i < 4; i++) {
      last_ticks_[i] = s->ticks[i];
    }
    last_uptime_ms_ = s->uptime_ms;
    boot_id_ = s->boot_id;
    odom_init_ = true;
  } else {
    odom_init_ = false;
  }
}

// 对数空间插值协方差(移动值 -> 静止值), 避免跨数量级切换时卡尔曼增益跳变
static double var_lerp_log(double r_moving, double r_static, double s)
{
  if (s <= 0.0) {return r_moving;}
  if (s >= 1.0) {return r_static;}
  const double la = std::log(r_moving);
  const double lb = std::log(r_static);
  return std::exp(la + s * (lb - la));
}

void ChassisDriverNode::publishOdomLocked(
  double dx, double dy, double dyaw, double dt, int64_t recv_ns)
{
  const double th_mid = yaw_ + dyaw * 0.5;
  const double c = std::cos(th_mid);
  const double s = std::sin(th_mid);
  x_ += dx * c - dy * s;
  y_ += dx * s + dy * c;
  yaw_ += dyaw;
  while (yaw_ > kPi) {
    yaw_ -= 2.0 * kPi;
  }
  while (yaw_ < -kPi) {
    yaw_ += 2.0 * kPi;
  }

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = fwStamp(recv_ns);
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation.x = 0.0;
  odom.pose.pose.orientation.y = 0.0;
  odom.pose.pose.orientation.z = std::sin(yaw_ * 0.5);
  odom.pose.pose.orientation.w = std::cos(yaw_ * 0.5);
  if (dt > 1e-6) {
    odom.twist.twist.linear.x = dx / dt;
    odom.twist.twist.linear.y = dy / dt;
    odom.twist.twist.angular.z = dyaw / dt;
  }
  // 麦轮横向滑动大, y 方向给大一点协方差; 静止时(方差切换) twist 钉到极小值:
  // 静止时 tick 增量恒为 0, 速度是精确 0, 可以硬钉(ZUPT), EKF 速率状态被轮式接管
  const double vsc = variance_switch_ ? static_scale_.load(std::memory_order_relaxed) : 0.0;
  odom.pose.covariance[0] = 0.002;
  odom.pose.covariance[7] = 0.005;
  odom.pose.covariance[14] = 1e6;
  odom.pose.covariance[21] = 1e6;
  odom.pose.covariance[28] = 1e6;
  odom.pose.covariance[35] = 0.02;
  odom.twist.covariance[0] = var_lerp_log(0.001, static_wheel_twist_var_, vsc);
  odom.twist.covariance[7] = var_lerp_log(0.002, static_wheel_twist_var_, vsc);
  odom.twist.covariance[14] = 1e6;
  odom.twist.covariance[21] = 1e6;
  odom.twist.covariance[28] = 1e6;
  odom.twist.covariance[35] = var_lerp_log(0.005, static_wheel_twist_var_, vsc);

  odom_pub_->publish(odom);

  if (tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = x_;
    tf.transform.translation.y = y_;
    tf.transform.rotation.z = std::sin(yaw_ * 0.5);
    tf.transform.rotation.w = std::cos(yaw_ * 0.5);
    tf_broadcaster_->sendTransform(tf);
  }
}

void ChassisDriverNode::onWheel(const WheelSample & s)
{
  double dx = 0.0;
  double dy = 0.0;
  double dyaw = 0.0;
  double dt = 0.0;
  bool do_publish = false;

  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    wheel_ = s;
    have_wheel_ = true;

    if (!odom_init_ || s.boot_id != boot_id_) {
      if (odom_init_) {
        RCLCPP_WARN(
          get_logger(), "固件重启 (boot_id %u -> %u), 复位里程计基准", boot_id_, s.boot_id);
        x_ = y_ = yaw_ = 0.0;
        // 复位后固件回到"电机未使能 + 默认上报频率", 需要重新配置。
        // 电机不自动再使能: 重启可能是电源瞬断, 这时候不该自己动起来。
        streams_configured_.store(false);
        motors_enabled_.store(false);
        RCLCPP_ERROR(
          get_logger(), "电机输出已随固件复位关闭, 确认安全后调用 ~/motors_enable");
      }
      resetOdometryLocked(&s);
      return;
    }
    if (s.uptime_ms <= last_uptime_ms_) {
      last_uptime_ms_ = s.uptime_ms;
      return;
    }
    dt = static_cast<double>(s.uptime_ms - last_uptime_ms_) / 1000.0;
    if (dt > kMaxDt) {
      resetOdometryLocked(&s);
      return;
    }

    int64_t d[4];
    bool jump = false;
    for (int i = 0; i < 4; i++) {
      d[i] = static_cast<int64_t>(s.ticks[i]) - last_ticks_[i];
      if (d[i] > kMaxTicksStep || d[i] < -kMaxTicksStep) {
        jump = true;
      }
    }
    last_uptime_ms_ = s.uptime_ms;
    for (int i = 0; i < 4; i++) {
      last_ticks_[i] = s.ticks[i];
    }
    if (jump) {
      return;
    }

    // ---- 静止检测(移动/静止方差切换): 连续 N 帧四轮 tick 增量全为 0 ----
    // tick 是累积计数, 低于单帧分辨率的慢爬行也会周期性出现非零增量 → 不会被误判为静止;
    // 一旦出现非零增量立即判为运动(退出快, 进入慢, 天然滞回)。
    if (variance_switch_) {
      const bool all_zero = (d[0] == 0) && (d[1] == 0) && (d[2] == 0) && (d[3] == 0);
      if (all_zero) {
        static_frame_count_++;
      } else {
        static_frame_count_ = 0;
      }
      const bool target_static = static_frame_count_ >= static_frames_;
      double sc = static_scale_.load(std::memory_order_relaxed);
      const double ramp = dt / std::max(static_ramp_s_, 1e-3);
      sc += target_static ? ramp : -ramp;
      if (sc > 1.0) {sc = 1.0;}
      if (sc < 0.0) {sc = 0.0;}
      static_scale_.store(sc, std::memory_order_relaxed);
    }

    const double m_per_tick =
      2.0 * kPi * wheel_radius_ / wheel_ticks_per_rev_ * linear_scale_;
    // 角色顺序: FL, FR, RL, RR
    double w[4];
    for (int r = 0; r < 4; r++) {
      w[r] = static_cast<double>(d[wheel_role_to_motor_[r]]) * wheel_sign_[r] * m_per_tick;
    }
    const double k = 0.5 * (wheel_sep_x_ + wheel_sep_y_);
    dx = 0.25 * (w[0] + w[1] + w[2] + w[3]);
    dy = 0.25 * (w[1] + w[2] - w[0] - w[3]);
    dyaw = (w[1] + w[3] - w[0] - w[2]) / (4.0 * k);
    do_publish = true;
  }

  if (do_publish && rclcpp::ok()) {
    std::lock_guard<std::mutex> lk(state_mutex_);
    publishOdomLocked(dx, dy, dyaw, dt, s.recv_ns);
  }
}

void ChassisDriverNode::onImu(const ImuSample & s)
{
  sensor_msgs::msg::Imu msg;
  msg.header.stamp = fwStamp(s.recv_ns);
  msg.header.frame_id = imu_frame_;
  if (imu_fix_orientation_) {
    // 实测(2026-12-02 旋转对比): DMP 四元数提取的 yaw 与车体 yaw 反号(芯片倒装, Z 轴朝下)。
    // 2D 用途取 yaw 取反、roll/pitch 置 0; 零点任意, 配合 EKF imu0_relative=true 自动对齐。
    const double w = s.q[0], x = s.q[1], y = s.q[2], z = s.q[3];
    const double yaw_dmp =
      std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    const double yaw_body = -yaw_dmp;
    msg.orientation.w = std::cos(yaw_body * 0.5);
    msg.orientation.x = 0.0;
    msg.orientation.y = 0.0;
    msg.orientation.z = std::sin(yaw_body * 0.5);
  } else {
    msg.orientation.w = s.q[0];
    msg.orientation.x = s.q[1];
    msg.orientation.y = s.q[2];
    msg.orientation.z = s.q[3];
  }
  double ax = s.acc[0];
  double ay = s.acc[1];
  double az = s.acc[2];
  if (imu_remove_gravity_) {
    // sensor_msgs/Imu 规范要求加速度不含重力: a_out = a_meas - R_body_world * (0,0,g)
    double w = s.q[0], x = s.q[1], y = s.q[2], z = s.q[3];
    const double n = std::sqrt(w * w + x * x + y * y + z * z);
    if (n > 1e-6) {
      w /= n; x /= n; y /= n; z /= n;
      const double g = 9.80665;
      // 用四元数把世界系(0,0,g)转到机体系
      const double gx = 2.0 * (x * z + w * y) * g;
      const double gy = 2.0 * (y * z - w * x) * g;
      const double gz = (w * w - x * x - y * y + z * z) * g;
      ax -= gx;
      ay -= gy;
      az -= gz;
    }
  }
  msg.linear_acceleration.x = ax;
  msg.linear_acceleration.y = ay;
  msg.linear_acceleration.z = az;
  msg.angular_velocity.x = s.gyro[0];
  msg.angular_velocity.y = s.gyro[1];
  msg.angular_velocity.z = s.gyro[2];

  // DMP 姿态的可信度(经验值); 上层用 EKF 时这些权重影响不大
  // 静止时(方差切换): yaw 方差放到极大(撤掉漂移中的 DMP 锚), 陀螺方差放大(撤掉温漂零偏速率)。
  // yaw 静止值需 ~1e9 量级: Q_yaw=0.06/s 会让 P 无界增长, 小方差只是加滞后, 漂移终会流回。
  const double isc = variance_switch_ ? static_scale_.load(std::memory_order_relaxed) : 0.0;
  msg.orientation_covariance[0] = 0.01;
  msg.orientation_covariance[4] = 0.01;
  msg.orientation_covariance[8] = var_lerp_log(0.05, static_imu_yaw_var_, isc);
  msg.angular_velocity_covariance[0] = 1e-4;
  msg.angular_velocity_covariance[4] = 1e-4;
  msg.angular_velocity_covariance[8] = var_lerp_log(2e-4, static_gyro_var_, isc);
  msg.linear_acceleration_covariance[0] = 0.02;
  msg.linear_acceleration_covariance[4] = 0.02;
  msg.linear_acceleration_covariance[8] = 0.05;

  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    imu_ = s;
    have_imu_ = true;
  }
  if (rclcpp::ok()) {
    imu_pub_->publish(msg);
  }
}

void ChassisDriverNode::onArm(const ArmSample & s)
{
  std::lock_guard<std::mutex> lk(state_mutex_);
  arm_ = s;
  have_arm_ = true;
}

void ChassisDriverNode::onStatus(const StatusSample & s)
{
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    status_ = s;
    have_status_ = true;
  }

  // 跟随固件的实际使能状态: 固件上电即使能, 节点默认就绪; 固件因通信超时/
  // 故障/急停把输出关掉时节点要跟着认账, 否则会一直给一个不动的底盘发指令。
  if (s.flags & FLAG_MOTOR_ENABLED) {
    motors_enabled_.store(true);
    motor_disabled_hits_.store(0);
  } else if (motors_enabled_.load()) {
    const int hits = motor_disabled_hits_.fetch_add(1) + 1;
    if (hits == 5) {
      RCLCPP_ERROR(
        get_logger(),
        "固件已关闭电机输出 (flags=0x%08X: %s)。清故障: ros2 service call "
        "~/clear_fault std_srvs/srv/Trigger, 再 ~/motors_enable true",
        s.flags, flagsToString(s.flags).c_str());
    }
    if (hits > 5) {
      motors_enabled_.store(false);
    }
  } else {
    motor_disabled_hits_.store(0);
  }
}

// ============================ 定时器 ============================
void ChassisDriverNode::tickCmdVel()
{
  if (shutting_down_.load() || !motors_enabled_.load()) {
    return;
  }
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  bool has_target = false;
  {
    std::lock_guard<std::mutex> lk(cmd_mutex_);
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_cmd_steady_).count();
    if (has_cmd_ && age <= cmd_vel_timeout_) {
      vx = cmd_vx_;
      vy = cmd_vy_;
      wz = cmd_wz_;
      has_target = true;
    }
  }
  static bool was_moving = false;
  if (!has_target && was_moving) {
    RCLCPP_INFO(get_logger(), "cmd_vel 超时(%.2f s), 停车", cmd_vel_timeout_);
  }
  was_moving = has_target;

  vx = clampd(vx, -max_vx_, max_vx_);
  vy = clampd(vy, -max_vy_, max_vy_);
  wz = clampd(wz, -max_wz_, max_wz_);

  std::vector<uint8_t> p(6);
  wr_i16(&p[0], static_cast<int16_t>(std::lround(vx * 1000.0)));
  wr_i16(&p[2], static_cast<int16_t>(std::lround(vy * 1000.0)));
  wr_i16(&p[4], static_cast<int16_t>(std::lround(wz * 1000.0)));
  board_.sendOnly(MSG_SET_VELOCITY, p);
}

void ChassisDriverNode::tickJointState()
{
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = now();
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    if (have_wheel_) {
      for (int r = 0; r < 4; r++) {
        const int m = static_cast<int>(wheel_role_to_motor_[r]);
        msg.name.push_back(wheel_joint_names_[r]);
        msg.position.push_back(
          static_cast<double>(wheel_.ticks[m]) / wheel_ticks_per_rev_ * 2.0 * kPi *
          wheel_sign_[r]);
        msg.velocity.push_back(
          static_cast<double>(wheel_.mm_s[m]) / 1000.0 / wheel_radius_ * wheel_sign_[r]);
      }
    }
    if (have_arm_) {
      std::array<float, 8> pos {};
      std::array<bool, 8> got {};
      for (uint8_t k = 0; k < arm_.n && k < 8; k++) {
        const uint8_t j = arm_.joint[k];
        if (j < pos.size()) {
          pos[j] = arm_.deg[k];
          got[j] = true;
        }
      }
      for (size_t j = 0; j < arm_joint_names_.size(); j++) {
        if (j < got.size() && got[j]) {
          msg.name.push_back(arm_joint_names_[j]);
          msg.position.push_back(pos[j] * kDegToRad);
          msg.velocity.push_back(0.0);   // 舵机没有可用的速度回读
        }
      }
    }
  }
  if (rclcpp::ok() && !msg.name.empty()) {
    joint_pub_->publish(msg);
  }
}

void ChassisDriverNode::tickSlow()
{
  if (shutting_down_.load()) {
    return;
  }

  // 板子后插上 / 固件复位 都会走到这里
  if (board_.connected() && !streams_configured_.load()) {
    configureStreams();
    sendHostIp();
    if (arm_enabled_) {
      loadArmConfig();
    }
  }

  uint16_t batt_mv = 0;
  uint32_t flags = 0;
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    batt_mv = status_.battery_mv;
    flags = status_.flags;
  }

  // 电池百分比(0x11)
  float percent = std::numeric_limits<float>::quiet_NaN();
  {
    std::vector<uint8_t> rsp;
    if (board_.connected() &&
      board_.request(MSG_GET_BATTERY, {}, &rsp, request_timeout_ms_) && rsp.size() >= 4)
    {
      percent = static_cast<float>(rsp[3]) / 100.0f;
    }
  }

  sensor_msgs::msg::BatteryState bat;
  bat.header.stamp = now();
  bat.voltage = static_cast<float>(batt_mv) / 1000.0f;
  bat.percentage = percent;
  bat.present = true;
  bat.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
  // 固件的低压停车已取消(bit2/bit3 恒为 0), 健康度改由本节点按电压判断, 只做提示不控电机
  if (batt_mv > 1000 && batt_mv < 10500) {
    bat.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
  } else {
    bat.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_GOOD;
  }
  if (rclcpp::ok()) {
    battery_pub_->publish(bat);
  }

  // IMU 诊断(0x86), 1 Hz
  {
    std::vector<uint8_t> rsp;
    if (board_.connected() &&
      board_.request(MSG_IMU_DIAG, {}, &rsp, request_timeout_ms_) && rsp.size() >= 29)
    {
      std::lock_guard<std::mutex> lk(state_mutex_);
      imu_dmp_ok_ = rsp[1] != 0;
      imu_bad_norm_ = static_cast<uint32_t>(
        rsp[2] | (rsp[3] << 8) | (rsp[4] << 16) | (rsp[5] << 24));
      imu_fifo_err_ = static_cast<uint16_t>(rsp[8] | (rsp[9] << 8));
      imu_i2c_err_ = static_cast<uint16_t>(rsp[10] | (rsp[11] << 8));
      const uint32_t gdot = static_cast<uint32_t>(
        rsp[25] | (rsp[26] << 8) | (rsp[27] << 16) | (rsp[28] << 24));
      std::memcpy(&imu_gravity_dot_, &gdot, sizeof(float));
      imu_diag_valid_ = true;
    }
  }

  // 标定存储状态(0x4D), 5 s 一次
  static int slow_div = 0;
  if (board_.connected() && (++slow_div % 5) == 0) {
    std::vector<uint8_t> rsp;
    if (board_.request(MSG_ARM_CFG_STATUS, {}, &rsp, request_timeout_ms_) && rsp.size() >= 5) {
      std::lock_guard<std::mutex> lk(state_mutex_);
      arm_cfg_pending_ = rsp[1] != 0;
      arm_cfg_last_save_rc_ = static_cast<int8_t>(rsp[2]);
      arm_cfg_scan_hz_ = rsp[3];
      arm_cfg_joint_count_ = rsp[4];
    }
  }

  // ---------------- 诊断 ----------------
  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = now();

  auto add = [&arr](const std::string & name, uint8_t level, const std::string & msg) {
      diagnostic_msgs::msg::DiagnosticStatus st;
      st.name = name;
      st.level = level;
      st.message = msg;
      arr.status.push_back(st);
      return arr.status.size() - 1;
    };
  auto kv = [&arr](size_t idx, const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue e;
      e.key = k;
      e.value = v;
      arr.status[idx].values.push_back(e);
    };

  const LinkStats ls = board_.stats();

  {
    const bool ok = board_.connected();
    size_t i = add(
      "chassis_driver: serial link",
      ok ? diagnostic_msgs::msg::DiagnosticStatus::OK :
      diagnostic_msgs::msg::DiagnosticStatus::ERROR,
      ok ? "connected" : "disconnected");
    kv(i, "port", port_);
    kv(i, "frames_rx", std::to_string(ls.frames_rx));
    kv(i, "crc_errors", std::to_string(ls.crc_errors));
    kv(i, "timeouts", std::to_string(ls.timeouts));
    kv(i, "latency_ms", std::to_string(ls.last_latency_ms));
    kv(i, "max_latency_ms", std::to_string(ls.max_latency_ms));
    kv(i, "reconnects", std::to_string(ls.reconnects));
    kv(i, "firmware", fw_name_ + " v" + std::to_string(fw_version_ >> 8) + "." +
      std::to_string(fw_version_ & 0xFF));
  }

  {
    uint8_t level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    std::string text = "ok";
    if (flags & FLAG_EMERGENCY) {
      level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      text = "emergency stop latched";
    } else if (flags & FLAG_MOTOR_FAULT) {
      level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      text = "motor fault";
    } else if (flags & FLAG_COMM_TIMEOUT) {
      level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      text = "host comm timeout";
    } else if (!(flags & FLAG_MOTOR_ENABLED)) {
      text = "disabled";
    }
    size_t i = add("chassis_driver: motors", level, text);
    kv(i, "enabled", (flags & FLAG_MOTOR_ENABLED) ? "true" : "false");
    kv(i, "fault", (flags & FLAG_MOTOR_FAULT) ? "true" : "false");
    kv(i, "comm_timeout", (flags & FLAG_COMM_TIMEOUT) ? "true" : "false");
    kv(i, "hw_enable_switch", (flags & FLAG_HW_EN_SWITCH) ? "closed" : "open");
  }

  {
    uint8_t level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    std::string text = "ok";
    if (!(flags & FLAG_IMU_OK)) {
      level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      text = "imu not ready";
    } else if (!(flags & FLAG_IMU_DMP)) {
      level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      text = "complementary filter fallback";
    } else if (imu_diag_valid_ && imu_gravity_dot_ < 0.9f) {
      text = "attitude/accel mismatch";
    }
    size_t i = add("chassis_driver: imu", level, text);
    kv(i, "dmp", (flags & FLAG_IMU_DMP) ? "true" : "false");
    kv(i, "calibrated", (flags & FLAG_IMU_CALIBRATED) ? "true" : "false");
    if (imu_diag_valid_) {
      kv(i, "gravity_dot", std::to_string(imu_gravity_dot_));
      kv(i, "fifo_err", std::to_string(imu_fifo_err_));
      kv(i, "i2c_err", std::to_string(imu_i2c_err_));
      kv(i, "bad_norm", std::to_string(imu_bad_norm_));
    }
  }

  {
    // 固件已取消低压停车, 只显示电压; 低于 10.5V 标 WARN 提醒充电, 不再当故障
    uint8_t level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    std::string text = "ok";
    if (batt_mv > 1000 && batt_mv < 10500) {
      level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      text = "low voltage (no cutoff)";
    }
    size_t i = add("chassis_driver: battery", level, text);
    kv(i, "voltage", std::to_string(static_cast<double>(batt_mv) / 1000.0));
  }

  if (arm_enabled_) {
    size_t i = add(
      "chassis_driver: arm", diagnostic_msgs::msg::DiagnosticStatus::OK,
      arm_cfg_pending_ ? "saving calibration" : "ok");
    kv(i, "joints", std::to_string(arm_cfg_joint_count_));
    kv(i, "scan_hz", std::to_string(arm_cfg_scan_hz_));
    kv(i, "last_save_rc", std::to_string(static_cast<int>(arm_cfg_last_save_rc_)));
    kv(i, "servo_bus_busy", (flags & FLAG_SERVO_BUSY) ? "true" : "false");
  }

  if (rclcpp::ok()) {
    diag_pub_->publish(arr);
  }
}

// ============================ 速度指令 ============================
void ChassisDriverNode::onTwist(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(cmd_mutex_);
  cmd_vx_ = msg->linear.x;
  cmd_vy_ = msg->linear.y;
  cmd_wz_ = msg->angular.z;
  last_cmd_steady_ = std::chrono::steady_clock::now();
  has_cmd_ = true;
  if (!motors_enabled_.load()) {
    RCLCPP_WARN_ONCE(get_logger(), "收到 cmd_vel 但电机未使能, 指令被忽略");
  }
}

void ChassisDriverNode::onTwistStamped(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(cmd_mutex_);
  cmd_vx_ = msg->twist.linear.x;
  cmd_vy_ = msg->twist.linear.y;
  cmd_wz_ = msg->twist.angular.z;
  last_cmd_steady_ = std::chrono::steady_clock::now();
  has_cmd_ = true;
  if (!motors_enabled_.load()) {
    RCLCPP_WARN_ONCE(get_logger(), "收到 cmd_vel 但电机未使能, 指令被忽略");
  }
}

void ChassisDriverNode::onArmJointCommand(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!arm_enabled_ || shutting_down_.load()) {
    return;
  }
  if (arm_action_busy_.load()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "轨迹正在执行, 忽略 %s 上的指令", arm_cmd_topic_.c_str());
    return;
  }

  const size_t n = msg->position.size();
  if (n == 0 || n > arm_joint_names_.size()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "%s: position 数量 %zu 不合法",
      arm_cmd_topic_.c_str(), n);
    return;
  }

  std::vector<uint8_t> idx(n, 0);
  if (msg->name.empty()) {
    for (size_t i = 0; i < n; i++) {
      idx[i] = static_cast<uint8_t>(i);
    }
  } else {
    if (msg->name.size() != n) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "%s: name 与 position 长度不一致",
        arm_cmd_topic_.c_str());
      return;
    }
    for (size_t i = 0; i < n; i++) {
      auto it = arm_index_.find(msg->name[i]);
      if (it == arm_index_.end()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "%s: 未知关节 %s",
          arm_cmd_topic_.c_str(), msg->name[i].c_str());
        return;
      }
      idx[i] = it->second;
    }
  }

  // 速度: 默认 arm_cmd_speed_dps; 如果给了 velocity(rad/s) 就用最大的那个
  double speed = arm_cmd_speed_dps_;
  if (msg->velocity.size() == n) {
    double v = 0.0;
    for (double w : msg->velocity) {
      v = std::max(v, std::fabs(w) * kRadToDeg);
    }
    if (v > 0.5) {
      speed = v;
    }
  }
  speed = clampd(speed, 1.0, 1000.0);

  std::vector<uint8_t> payload(1 + n * 5, 0);
  payload[0] = static_cast<uint8_t>(n);
  size_t clamped = 0;
  for (size_t i = 0; i < n; i++) {
    const uint8_t j = idx[i];
    double deg = msg->position[i] * kRadToDeg;
    if (j < arm_min_deg_.size()) {
      const double lo = arm_min_deg_[j];
      const double hi = arm_max_deg_[j];
      if (deg < lo) {
        deg = lo;
        clamped++;
      } else if (deg > hi) {
        deg = hi;
        clamped++;
      }
    }
    uint8_t * o = &payload[1 + i * 5];
    o[0] = j;
    wr_i16(&o[1], static_cast<int16_t>(std::lround(deg * 10.0)));
    wr_u16(&o[3], static_cast<uint16_t>(std::lround(speed * 10.0)));
  }
  if (clamped > 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "%s: %zu 个关节超限, 已夹到边界",
      arm_cmd_topic_.c_str(), clamped);
  }

  std::vector<uint8_t> rsp;
  if (!board_.request(MSG_ARM_MOVE, payload, &rsp, request_timeout_ms_) || rsp.empty() ||
    rsp[0] != PROTO_OK)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "%s: 下发失败 (%s)", arm_cmd_topic_.c_str(),
      rsp.empty() ? "无应答" : statusName(rsp[0]));
    return;
  }
  RCLCPP_DEBUG(get_logger(), "机械臂话题指令已下发, %zu 关节, %.1f°/s", n, speed);
}

double ChassisDriverNode::clampd(double v, double lo, double hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// ============================ 机械臂标定同步 ============================
bool ChassisDriverNode::readJointRaw(uint8_t joint, int16_t & raw, std::string & err)
{
  // 先让固件立刻回读一次(0x48), 否则拿到的是后台扫描缓存, 手刚摆好的位置可能还没刷新
  {
    std::vector<uint8_t> scratch;
    (void)board_.request(MSG_ARM_READ, std::vector<uint8_t> {joint}, &scratch, 200);
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
  }
  std::vector<uint8_t> rsp;
  if (!board_.request(MSG_ARM_GET, std::vector<uint8_t> {joint}, &rsp, request_timeout_ms_) ||
    rsp.size() < 8 || rsp[0] != PROTO_OK || rsp[1] < 1)
  {
    err = "读取原始位置失败";
    return false;
  }
  // 0x46 应答: status, n, n×{u8 joint, i16 deg×10, i16 raw, u8 flags}
  raw = rd_i16(&rsp[5]);
  return true;
}

bool ChassisDriverNode::writeJointCfg(
  uint8_t joint, int16_t raw_min, int16_t raw_max,
  float deg_min, float deg_max, std::string & err)
{
  if (joint >= arm_cfg_.size() || !arm_cfg_[joint].valid) {
    err = "该关节没有有效标定";
    return false;
  }
  const long dmin10 = std::lround(static_cast<double>(deg_min) * 10.0);
  const long dmax10 = std::lround(static_cast<double>(deg_max) * 10.0);
  if (std::labs(dmin10) > 32760 || std::labs(dmax10) > 32760) {
    err = "角度超出 ±3276.7°";
    return false;
  }
  std::vector<uint8_t> payload(10, 0);
  payload[0] = joint;
  payload[1] = static_cast<uint8_t>(arm_cfg_[joint].servo_id);
  wr_i16(&payload[2], raw_min);
  wr_i16(&payload[4], raw_max);
  wr_i16(&payload[6], static_cast<int16_t>(dmin10));
  wr_i16(&payload[8], static_cast<int16_t>(dmax10));

  std::vector<uint8_t> rsp;
  if (!board_.request(MSG_ARM_CONFIG, payload, &rsp, request_timeout_ms_) || rsp.empty() ||
    rsp[0] != PROTO_OK)
  {
    err = rsp.empty() ? "写标定无应答" : statusName(rsp[0]);
    return false;
  }
  auto & c = arm_cfg_[joint];
  c.raw_min = raw_min;
  c.raw_max = raw_max;
  c.deg_min = static_cast<double>(dmin10) / 10.0;
  c.deg_max = static_cast<double>(dmax10) / 10.0;
  return true;
}

bool ChassisDriverNode::loadArmConfig()
{
  if (!board_.connected()) {
    return false;
  }
  std::vector<uint8_t> rsp;
  if (!board_.request(MSG_ARM_GET_CONFIG, {}, &rsp, request_timeout_ms_) ||
    rsp.size() < 2 || rsp[0] != PROTO_OK)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 30000, "0x4E 读取关节标定失败, 继续用 yaml 里的限位");
    return false;
  }
  const uint8_t n = rsp[1];
  if (rsp.size() < static_cast<size_t>(2 + n * 10)) {
    return false;
  }
  for (uint8_t k = 0; k < n; k++) {
    const uint8_t * o = &rsp[2 + k * 10];
    const uint8_t j = o[0];
    if (j >= arm_cfg_.size()) {
      continue;
    }
    auto & c = arm_cfg_[j];
    c.valid = true;
    c.servo_id = static_cast<int16_t>(o[1]);
    c.raw_min = rd_i16(&o[2]);
    c.raw_max = rd_i16(&o[4]);
    c.deg_min = static_cast<double>(rd_i16(&o[6])) / 10.0;
    c.deg_max = static_cast<double>(rd_i16(&o[8])) / 10.0;
  }
  arm_cfg_loaded_.store(true);
  applyArmLimitsFromCache();
  RCLCPP_INFO(get_logger(), "已从固件同步 %u 个关节的标定/限位", n);
  return true;
}

void ChassisDriverNode::applyArmLimitsFromCache()
{
  for (size_t j = 0; j < arm_joint_names_.size() && j < arm_cfg_.size(); j++) {
    if (!arm_cfg_[j].valid || j >= arm_min_deg_.size()) {
      continue;
    }
    const double a = arm_cfg_[j].deg_min;
    const double b = arm_cfg_[j].deg_max;
    arm_min_deg_[j] = std::min(a, b);
    arm_max_deg_[j] = std::max(a, b);
  }
}

// ============================ 机械臂 action ============================
rclcpp_action::GoalResponse ChassisDriverNode::handleGoal(
  const rclcpp_action::GoalUUID & uuid,
  std::shared_ptr<const FollowJointTrajectory::Goal> goal)
{
  (void)uuid;
  if (!arm_enabled_) {
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->trajectory.joint_names.empty() || goal->trajectory.points.empty()) {
    RCLCPP_WARN(get_logger(), "轨迹为空, 拒绝");
    return rclcpp_action::GoalResponse::REJECT;
  }
  for (const auto & n : goal->trajectory.joint_names) {
    if (arm_index_.find(n) == arm_index_.end()) {
      RCLCPP_WARN(get_logger(), "未知关节 %s, 拒绝", n.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
  }
  const size_t m = goal->trajectory.joint_names.size();
  for (const auto & pt : goal->trajectory.points) {
    if (pt.positions.size() != m) {
      RCLCPP_WARN(get_logger(), "轨迹点 positions 数量与关节数不一致, 拒绝");
      return rclcpp_action::GoalResponse::REJECT;
    }
  }
  // 限位: 在节点侧挡住, 不要依赖固件的静默夹紧
  for (const auto & pt : goal->trajectory.points) {
    for (size_t k = 0; k < m; k++) {
      const uint8_t j = arm_index_.at(goal->trajectory.joint_names[k]);
      const double deg = pt.positions[k] * kRadToDeg;
      if (j < arm_min_deg_.size() &&
        (deg < arm_min_deg_[j] - 0.5 || deg > arm_max_deg_[j] + 0.5))
      {
        RCLCPP_WARN(
          get_logger(), "关节 %u 目标 %.2f° 越限 [%.1f, %.1f]°, 拒绝",
          j, deg, arm_min_deg_[j], arm_max_deg_[j]);
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ChassisDriverNode::handleCancel(
  const std::shared_ptr<GoalHandleFJT> goal_handle)
{
  (void)goal_handle;
  return rclcpp_action::CancelResponse::ACCEPT;
}

void ChassisDriverNode::handleAccepted(const std::shared_ptr<GoalHandleFJT> goal_handle)
{
  // 同一时刻只允许一条轨迹在动: 新目标把旧目标的执行线程挤掉
  const uint64_t id = goal_seq_.fetch_add(1) + 1;
  std::lock_guard<std::mutex> lk(goal_threads_mutex_);
  goal_threads_.emplace_back([this, goal_handle, id]() {executeGoal(goal_handle, id);});
}

bool ChassisDriverNode::freezeArm(const std::string & why)
{
  std::vector<uint8_t> payload;
  size_t n = 0;
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    if (!have_arm_ || arm_.n == 0) {
      return false;
    }
    n = arm_.n;
    payload.assign(1 + n * 5, 0);
    payload[0] = static_cast<uint8_t>(n);
    for (size_t k = 0; k < n; k++) {
      uint8_t * o = &payload[1 + k * 5];
      o[0] = arm_.joint[k];
      wr_i16(&o[1], static_cast<int16_t>(std::lround(arm_.deg[k] * 10.0f)));
      wr_u16(&o[3], 10000);       // 1000 °/s -> 20 ms 内停住
    }
  }
  std::vector<uint8_t> rsp;
  bool ok = board_.request(MSG_ARM_MOVE, payload, &rsp, 500) && !rsp.empty() &&
    rsp[0] == PROTO_OK;
  RCLCPP_INFO(
    get_logger(), "机械臂冻结(%s): 当前角度已下发, %s", why.c_str(), ok ? "成功" : "失败");
  return ok;
}

void ChassisDriverNode::executeGoal(
  const std::shared_ptr<GoalHandleFJT> goal_handle, uint64_t goal_id)
{
  struct BusyGuard
  {
    std::atomic<bool> & flag;
    explicit BusyGuard(std::atomic<bool> & f)
    : flag(f) {flag.store(true);}
    ~BusyGuard() {flag.store(false);}
  } busy_guard(arm_action_busy_);

  const auto goal = goal_handle->get_goal();
  const auto & traj = goal->trajectory;
  auto result = std::make_shared<FollowJointTrajectory::Result>();

  const size_t m = traj.joint_names.size();
  std::vector<uint8_t> idx(m);
  for (size_t k = 0; k < m; k++) {
    idx[k] = arm_index_.at(traj.joint_names[k]);
  }

  const auto t_start = std::chrono::steady_clock::now();
  auto elapsed = [&t_start]() {
      return std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    };
  const double t0 = toSec(traj.points.front().time_from_start);

  RCLCPP_INFO(
    get_logger(), "执行轨迹: %zu 关节, %zu 点, 总时长 %.2f s",
    m, traj.points.size(), toSec(traj.points.back().time_from_start) - t0);

  std::vector<double> prev = traj.points.front().positions;

  for (size_t i = 1; i < traj.points.size(); i++) {
    const double due = toSec(traj.points[i].time_from_start) - t0;
    while (elapsed() < due) {
      if (goal_seq_.load() != goal_id) {
        result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
        result->error_string = "preempted by a newer goal";
        goal_handle->abort(result);
        return;
      }
      if (shutting_down_.load()) {
        result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
        result->error_string = "driver shutting down";
        goal_handle->abort(result);
        return;
      }
      if (goal_handle->is_canceling()) {
        freezeArm("cancel");
        result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
        result->error_string = "canceled";
        goal_handle->canceled(result);
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    const double prev_due = toSec(traj.points[i - 1].time_from_start) - t0;
    const double dur = std::max(1e-3, due - prev_due);
    double max_delta = 0.0;
    for (size_t k = 0; k < m; k++) {
      max_delta = std::max(
        max_delta, std::fabs(traj.points[i].positions[k] - prev[k]) * kRadToDeg);
    }
    const double speed = clampd(max_delta / dur, 1.0, 1000.0);

    std::vector<uint8_t> payload(1 + m * 5, 0);
    payload[0] = static_cast<uint8_t>(m);
    for (size_t k = 0; k < m; k++) {
      uint8_t * o = &payload[1 + k * 5];
      o[0] = idx[k];
      const double deg = traj.points[i].positions[k] * kRadToDeg;
      wr_i16(&o[1], static_cast<int16_t>(std::lround(deg * 10.0)));
      wr_u16(&o[3], static_cast<uint16_t>(std::lround(speed * 10.0)));
    }

    std::vector<uint8_t> rsp;
    if (!board_.request(MSG_ARM_MOVE, payload, &rsp, 500) || rsp.empty() ||
      rsp[0] != PROTO_OK)
    {
      const int code = rsp.empty() ? -1 : static_cast<int>(rsp[0]);
      RCLCPP_ERROR(
        get_logger(), "第 %zu 个轨迹点下发失败 (%s)", i,
        rsp.empty() ? "无应答" : statusName(code));
      result->error_code = FollowJointTrajectory::Result::PATH_TOLERANCE_VIOLATED;
      result->error_string =
        std::string("waypoint ") + std::to_string(i) + " failed: " +
        (rsp.empty() ? "no response" : statusName(code));
      goal_handle->abort(result);
      return;
    }
    prev = traj.points[i].positions;
  }

  // 等最后一个点到位
  const double total = toSec(traj.points.back().time_from_start) - t0;
  while (elapsed() < total) {
    if (goal_seq_.load() != goal_id) {
      result->error_code = FollowJointTrajectory::Result::INVALID_GOAL;
      result->error_string = "preempted by a newer goal";
      goal_handle->abort(result);
      return;
    }
    if (goal_handle->is_canceling()) {
      freezeArm("cancel");
      result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      result->error_string = "canceled";
      goal_handle->canceled(result);
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
  goal_handle->succeed(result);
  RCLCPP_INFO(get_logger(), "轨迹执行完成");
}

// ============================ 服务 ============================
void ChassisDriverNode::srvMotorsEnable(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
  std::shared_ptr<std_srvs::srv::SetBool::Response> res)
{
  res->success = setMotorsEnabled(req->data);
  res->message = res->success ? (req->data ? "motors enabled" : "motors disabled") :
    "firmware rejected request";
}

void ChassisDriverNode::srvArmTorque(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
  std::shared_ptr<std_srvs::srv::SetBool::Response> res)
{
  res->success = setArmTorque(req->data);
  res->message = res->success ? "ok" : "timeout or busy";
}

void ChassisDriverNode::srvClearFault(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  std::vector<uint8_t> rsp;
  res->success = board_.request(MSG_CLEAR_FAULT, {}, &rsp, request_timeout_ms_) &&
    !rsp.empty() && rsp[0] == PROTO_OK;
  res->message = res->success ? "fault cleared" : "no response";
  if (res->success) {
    RCLCPP_INFO(get_logger(), "固件故障已清除");
  }
}

void ChassisDriverNode::srvEmergencyStop(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  std::vector<uint8_t> rsp;
  res->success = board_.request(MSG_EMERGENCY_STOP, {}, &rsp, request_timeout_ms_) &&
    !rsp.empty() && rsp[0] == PROTO_OK;
  motors_enabled_.store(false);
  {
    std::lock_guard<std::mutex> lk(cmd_mutex_);
    has_cmd_ = false;
    cmd_vx_ = cmd_vy_ = cmd_wz_ = 0.0;
  }
  res->message = res->success ? "emergency stop latched" : "no response from board";
  if (res->success) {
    RCLCPP_ERROR(get_logger(), "急停已触发");
  }
}

void ChassisDriverNode::srvResetOdom(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  std::vector<uint8_t> rsp;
  const bool ok = board_.request(MSG_RESET_ODOM, {}, &rsp, request_timeout_ms_);
  {
    std::lock_guard<std::mutex> lk(state_mutex_);
    resetOdometryLocked(have_wheel_ ? &wheel_ : nullptr);
  }
  res->success = ok;
  res->message = ok ? "odometry reset" : "no response from board";
}

void ChassisDriverNode::srvArmRead(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  std::vector<uint8_t> rsp;
  const bool ok = board_.request(MSG_ARM_READ, std::vector<uint8_t> {0xFF}, &rsp,
      request_timeout_ms_) && !rsp.empty() && rsp[0] == PROTO_OK;
  res->success = ok;
  res->message = ok ? "read queued" : "bus busy or no response";
}

void ChassisDriverNode::srvArmDefaults(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  std::vector<uint8_t> rsp;
  const bool ok = board_.request(MSG_ARM_DEFAULTS, {}, &rsp, request_timeout_ms_) &&
    !rsp.empty() && rsp[0] == PROTO_OK;
  res->success = ok;
  if (ok) {
    (void)loadArmConfig();
  }
  res->message = ok ?
    "defaults applied, flash commit queued" :
    "rejected (motors enabled?) or no response";
}

void ChassisDriverNode::srvImuCalibrate(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  std::vector<uint8_t> rsp;
  const bool ok = board_.request(MSG_IMU_CALIBRATE, {}, &rsp, request_timeout_ms_) &&
    !rsp.empty() && rsp[0] == PROTO_OK;
  res->success = ok;
  res->message = ok ? "calibration started, keep the robot still for ~5 s" : "no response";
}

void ChassisDriverNode::srvArmConfig(
  const std::shared_ptr<ArmJointConfig::Request> req,
  std::shared_ptr<ArmJointConfig::Response> res)
{
  if (req->joint >= arm_joint_names_.size()) {
    res->success = false;
    res->message = "joint index out of range";
    return;
  }
  std::vector<uint8_t> p(10, 0);
  p[0] = req->joint;
  p[1] = req->servo_id;
  wr_i16(&p[2], req->raw_min);
  wr_i16(&p[4], req->raw_max);
  wr_i16(&p[6], static_cast<int16_t>(std::lround(req->deg_min * 10.0)));
  wr_i16(&p[8], static_cast<int16_t>(std::lround(req->deg_max * 10.0)));

  std::vector<uint8_t> rsp;
  const bool got = board_.request(MSG_ARM_CONFIG, p, &rsp, request_timeout_ms_);
  if (!got || rsp.empty()) {
    res->success = false;
    res->message = "no response";
    return;
  }
  res->success = rsp[0] == PROTO_OK;
  res->message = res->success ? "applied, flash commit queued (stop motors first)" :
    statusName(rsp[0]);
  if (res->success) {
    arm_min_deg_[req->joint] = std::min(req->deg_min, req->deg_max);
    arm_max_deg_[req->joint] = std::max(req->deg_min, req->deg_max);
    (void)loadArmConfig();      // 以固件为准再对齐一次
  }
}

void ChassisDriverNode::srvArmConfigStatus(
  const std::shared_ptr<ArmConfigStatus::Request> req,
  std::shared_ptr<ArmConfigStatus::Response> res)
{
  (void)req;
  std::vector<uint8_t> rsp;
  if (!board_.request(MSG_ARM_CFG_STATUS, {}, &rsp, request_timeout_ms_) || rsp.size() < 5) {
    res->pending = false;
    res->last_save_result = -99;
    res->scan_hz = 0;
    res->joint_count = 0;
    return;
  }
  res->pending = rsp[1] != 0;
  res->last_save_result = static_cast<int8_t>(rsp[2]);
  res->scan_hz = rsp[3];
  res->joint_count = rsp[4];
}

void ChassisDriverNode::srvArmRaw(
  const std::shared_ptr<ArmJointRaw::Request> req,
  std::shared_ptr<ArmJointRaw::Response> res)
{
  std::vector<uint8_t> rsp;
  const std::vector<uint8_t> payload {req->joint};
  if (!board_.request(MSG_ARM_GET, payload, &rsp, request_timeout_ms_) || rsp.size() < 2 ||
    rsp[0] != PROTO_OK)
  {
    res->success = false;
    res->message = rsp.empty() ? "no response" : statusName(rsp[0]);
    return;
  }
  const uint8_t n = rsp[1];
  if (rsp.size() < static_cast<size_t>(2 + n * 6)) {
    res->success = false;
    res->message = "short response";
    return;
  }
  for (uint8_t k = 0; k < n; k++) {
    const uint8_t * o = &rsp[2 + k * 6];
    res->joints.push_back(o[0]);
    res->deg.push_back(static_cast<float>(rd_i16(&o[1])) / 10.0f);
    res->raw.push_back(rd_i16(&o[3]));
    res->valid.push_back((o[5] & 0x01U) != 0);
  }
  res->success = !res->joints.empty();
  res->message = res->success ? "ok" : "no joints";
}

void ChassisDriverNode::srvArmSetZero(
  const std::shared_ptr<ArmSetZero::Request> req,
  std::shared_ptr<ArmSetZero::Response> res)
{
  if (req->joint >= arm_joint_names_.size()) {
    res->success = false;
    res->message = "joint index out of range";
    return;
  }
  if (motors_enabled_.load()) {
    res->success = false;
    res->message =
      "先关电机: ros2 service call ~/motors_enable std_srvs/srv/SetBool \"{data: false}\"";
    return;
  }
  if (!arm_cfg_loaded_.load() && !loadArmConfig()) {
    res->success = false;
    res->message = "读不到固件标定(0x4E)";
    return;
  }
  const auto & cfg = arm_cfg_[req->joint];
  if (!cfg.valid) {
    res->success = false;
    res->message = "该关节没有有效标定";
    return;
  }
  const double raw_span = static_cast<double>(cfg.raw_max) - static_cast<double>(cfg.raw_min);
  if (std::fabs(raw_span) < 1e-6) {
    res->success = false;
    res->message = "标定 raw_min == raw_max";
    return;
  }

  int16_t raw_now = 0;
  std::string err;
  if (!readJointRaw(req->joint, raw_now, err)) {
    res->success = false;
    res->message = err;
    return;
  }
  res->raw_now = raw_now;

  // 平移映射: raw 区间不动, 让 raw_now 正好等于 req->deg
  // span_deg 给了就按它改比例(负数=方向反过来), 没给就沿用当前跨度
  const double deg_span = (std::fabs(req->span_deg) > 0.01f) ?
    static_cast<double>(req->span_deg) : (cfg.deg_max - cfg.deg_min);
  if (std::fabs(deg_span) < 0.1) {
    res->success = false;
    res->message = "角度跨度为 0, 该关节标定无效";
    return;
  }
  const double scale = deg_span / raw_span;
  const double deg_min_new = req->deg - (raw_now - cfg.raw_min) * scale;
  const double deg_max_new = deg_min_new + deg_span;

  const int16_t rmin = cfg.raw_min;
  const int16_t rmax = cfg.raw_max;
  if (!writeJointCfg(
      req->joint, rmin, rmax, static_cast<float>(deg_min_new),
      static_cast<float>(deg_max_new), err))
  {
    res->success = false;
    res->message = err;
    return;
  }
  applyArmLimitsFromCache();

  const auto & c = arm_cfg_[req->joint];
  res->success = true;
  res->message = "ok, 当前姿态已定义为 " + std::to_string(req->deg) + "°, 跨度 " +
    std::to_string(deg_span) + "°";
  res->raw_min = c.raw_min;
  res->raw_max = c.raw_max;
  res->deg_min = static_cast<float>(c.deg_min);
  res->deg_max = static_cast<float>(c.deg_max);

  RCLCPP_INFO(
    get_logger(), "关节 %u 零点: raw %d -> %.1f°, 映射 raw[%d,%d] -> [%.1f, %.1f]°",
    req->joint, raw_now, req->deg, c.raw_min, c.raw_max, c.deg_min, c.deg_max);
}

void ChassisDriverNode::srvArmZero(
  const std::shared_ptr<ArmZero::Request> req,
  std::shared_ptr<ArmZero::Response> res)
{
  (void)req;
  if (motors_enabled_.load()) {
    res->success = false;
    res->message =
      "先关电机: ros2 service call ~/motors_enable std_srvs/srv/SetBool \"{data: false}\"";
    return;
  }
  if (!arm_cfg_loaded_.load() && !loadArmConfig()) {
    res->success = false;
    res->message = "读不到固件标定(0x4E)";
    return;
  }

  // 约定放在参数里, 一次调用就够: 竖直接爪闭合 -> 6 个关节全 0
  const bool dry = get_parameter("zero.dry_run").as_bool();
  const bool arm_inv = get_parameter("zero.arm_invert").as_bool();
  const bool g_inv = get_parameter("zero.gripper_invert").as_bool();
  const double arm_span = std::max(1.0, get_parameter("zero.arm_span_deg").as_double());
  const double g_span = std::max(1.0, get_parameter("zero.gripper_span_deg").as_double());
  const double g_travel = std::max(1.0, get_parameter("zero.gripper_raw_travel").as_double());

  const size_t n = arm_joint_names_.size();
  std::string problems;
  for (size_t j = 0; j < n && j < arm_cfg_.size(); j++) {
    if (!arm_cfg_[j].valid) {
      continue;
    }
    int16_t raw_now = 0;
    std::string err;
    if (!readJointRaw(static_cast<uint8_t>(j), raw_now, err)) {
      problems += "J" + std::to_string(j + 1) + ": " + err + "; ";
      continue;
    }

    int16_t rmin = 0;
    int16_t rmax = 1000;
    double dmin = 0.0;
    double dmax = 0.0;
    const bool is_gripper = (j + 1 == n);

    if (!is_gripper) {
      // 臂关节: 整个 raw 0..1000 对应 span, 当前姿态 = 0°
      const double span = arm_inv ? -arm_span : arm_span;
      const double scale = span / 1000.0;
      dmin = -static_cast<double>(raw_now) * scale;
      dmax = dmin + span;
    } else {
      // 夹爪: 只用"从闭合点往外 travel 个计数"这一段, 不做整程 240°
      const int dir = g_inv ? -1 : 1;
      int far = static_cast<int>(raw_now) + dir * static_cast<int>(std::lround(g_travel));
      far = std::max(0, std::min(1000, far));
      const double eff = std::fabs(static_cast<double>(far) - static_cast<double>(raw_now));
      const double deg_far = eff * g_span / g_travel;     // 保持 0.24°/计数 的比例
      if (eff < g_travel - 1.0) {
        problems += "J" + std::to_string(j + 1) + " 夹爪行程被舵机量程截断到 " +
          std::to_string(deg_far) + "°, 可把 zero.gripper_invert 反过来试; ";
      }
      if (dir > 0) {
        rmin = raw_now;
        rmax = static_cast<int16_t>(far);
        dmin = 0.0;
        dmax = deg_far;
      } else {
        rmin = static_cast<int16_t>(far);
        rmax = raw_now;
        dmin = deg_far;
        dmax = 0.0;
      }
    }

    if (!dry) {
      if (!writeJointCfg(
          static_cast<uint8_t>(j), rmin, rmax, static_cast<float>(dmin),
          static_cast<float>(dmax), err))
      {
        problems += "J" + std::to_string(j + 1) + ": " + err + "; ";
        continue;
      }
      const auto & c = arm_cfg_[j];
      dmin = c.deg_min;
      dmax = c.deg_max;
    }

    res->count++;
    res->raw_now.push_back(raw_now);
    res->deg_min.push_back(static_cast<float>(dmin));
    res->deg_max.push_back(static_cast<float>(dmax));

    RCLCPP_INFO(
      get_logger(), "%s J%zu: raw %d -> 0°, 映射 [%d,%d] -> [%.1f, %.1f]°",
      dry ? "[dry-run]" : "零点", j + 1, raw_now, rmin, rmax, dmin, dmax);
  }

  if (!dry) {
    applyArmLimitsFromCache();
    (void)loadArmConfig();
  }
  res->success = (res->count == n);
  if (dry) {
    res->message = "dry-run: 只计算未写入 (zero.dry_run:=false 才真正写)";
    if (!problems.empty()) {
      res->message += " | " + problems;
    }
  } else if (!problems.empty()) {
    res->message = problems;
  } else {
    res->message = "ok, 6 个关节已按当前姿态清零";
  }
}
}  // namespace chassis_driver
