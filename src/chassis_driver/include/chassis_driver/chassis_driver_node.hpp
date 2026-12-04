// Copyright 2026 kai01
// chassis_driver: RRC 控制板 ROS 2 驱动节点。
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "chassis_driver/board_client.hpp"
#include "chassis_driver/srv/arm_config_status.hpp"
#include "chassis_driver/srv/arm_joint_config.hpp"
#include "chassis_driver/srv/arm_joint_raw.hpp"
#include "chassis_driver/srv/arm_set_zero.hpp"
#include "chassis_driver/srv/arm_zero.hpp"

namespace chassis_driver
{

class ChassisDriverNode : public rclcpp::Node
{
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFJT = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;
  using ArmJointConfig = chassis_driver::srv::ArmJointConfig;
  using ArmConfigStatus = chassis_driver::srv::ArmConfigStatus;
  using ArmJointRaw = chassis_driver::srv::ArmJointRaw;
  using ArmSetZero = chassis_driver::srv::ArmSetZero;
  using ArmZero = chassis_driver::srv::ArmZero;

  ChassisDriverNode();
  ~ChassisDriverNode() override;

private:
  // ---------------- 参数 ----------------
  void declareParameters();
  void readParameters();
  void logConfig() const;

  // ---------------- 板子启动流程 ----------------
  bool waitConnected(int timeout_ms);
  void startup();
  void configureStreams();
  bool setMotorsEnabled(bool on);
  bool setArmTorque(bool on);
  /** 启动后把机械臂运动到配置文件里的初始化姿态(MSG_ARM_MOVE) */
  bool moveArmToInitPose();

  // ---------------- 板级回调(I/O 线程) ----------------
  void onWheel(const WheelSample & s);
  void onImu(const ImuSample & s);
  void onArm(const ArmSample & s);
  void onStatus(const StatusSample & s);

  // ---------------- 定时器 ----------------
  void tickCmdVel();
  void tickJointState();
  void tickSlow();

  // ---------------- ROS 接口 ----------------
  void onTwist(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onArmJointCommand(const sensor_msgs::msg::JointState::SharedPtr msg);
  void onTwistStamped(const geometry_msgs::msg::TwistStamped::SharedPtr msg);

  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const FollowJointTrajectory::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(
    const std::shared_ptr<GoalHandleFJT> goal_handle);
  void handleAccepted(const std::shared_ptr<GoalHandleFJT> goal_handle);
  void executeGoal(const std::shared_ptr<GoalHandleFJT> goal_handle, uint64_t goal_id);

  bool freezeArm(const std::string & why);

  // ---------------- 机械臂标定(以固件为准) ----------------
  /** 0x4E: 把固件里的关节标定拉到本地缓存, 并同步节点侧软限位 */
  bool loadArmConfig();
  void applyArmLimitsFromCache();
  /** 0x48+0x46: 让固件立刻回读一次再取原始位置 */
  bool readJointRaw(uint8_t joint, int16_t & raw, std::string & err);
  /** 0x47: 写单个关节的 raw/deg 映射 */
  bool writeJointCfg(
    uint8_t joint, int16_t raw_min, int16_t raw_max,
    float deg_min, float deg_max, std::string & err);

  // ---------------- 服务 ----------------
  void srvMotorsEnable(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res);
  void srvArmTorque(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res);
  void srvClearFault(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void srvEmergencyStop(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void srvResetOdom(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void srvArmRead(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void srvArmDefaults(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void srvImuCalibrate(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void srvArmConfig(
    const std::shared_ptr<ArmJointConfig::Request> req,
    std::shared_ptr<ArmJointConfig::Response> res);
  void srvArmConfigStatus(
    const std::shared_ptr<ArmConfigStatus::Request> req,
    std::shared_ptr<ArmConfigStatus::Response> res);
  void srvArmRaw(
    const std::shared_ptr<ArmJointRaw::Request> req,
    std::shared_ptr<ArmJointRaw::Response> res);
  void srvArmSetZero(
    const std::shared_ptr<ArmSetZero::Request> req,
    std::shared_ptr<ArmSetZero::Response> res);
  void srvArmZero(
    const std::shared_ptr<ArmZero::Request> req,
    std::shared_ptr<ArmZero::Response> res);

  // ---------------- 辅助 ----------------
  void publishOdomLocked(double dx, double dy, double dyaw, double dt, int64_t recv_ns);
  void sendHostIp();
  std::string resolveHostIp() const;
  void resetOdometryLocked(const WheelSample * s);
  rclcpp::Time fwStamp(int64_t recv_ns) const;
  static double clampd(double v, double lo, double hi);

  // ---------------- 参数值 ----------------
  std::string port_;
  int baud_ = 1000000;
  std::string odom_frame_ = "odom";
  std::string base_frame_ = "base_footprint";
  std::string imu_frame_ = "imu_link";
  bool publish_odom_tf_ = false;
  bool imu_remove_gravity_ = false;
  bool imu_fix_orientation_ = true;

  // ---- 移动/静止方差切换(2026-12-03) ----
  bool variance_switch_ = false;
  int static_frames_ = 25;
  double static_ramp_s_ = 0.5;
  double static_wheel_twist_var_ = 1.0e-6;
  double static_gyro_var_ = 0.05;
  double static_imu_yaw_var_ = 1.0e9;
  int static_frame_count_ = 0;              // 仅在 state_mutex_ 内访问
  std::atomic<double> static_scale_{0.0};   // 0=运动协方差, 1=静止协方差

  double wheel_radius_ = 0.04825;
  double wheel_sep_x_ = 0.195;
  double wheel_sep_y_ = 0.2242;
  double wheel_ticks_per_rev_ = 3960.0;
  double linear_scale_ = 1.0;
  std::vector<int64_t> wheel_role_to_motor_;
  std::vector<double> wheel_sign_;
  std::vector<std::string> wheel_joint_names_;

  bool arm_enabled_ = true;
  bool arm_torque_on_start_ = true;
  std::vector<std::string> arm_joint_names_;
  std::vector<double> arm_min_deg_;
  std::vector<double> arm_max_deg_;
  std::string arm_action_name_ = "arm_controller/follow_joint_trajectory";

  std::string arm_cmd_topic_ = "arm_joint_command";
  double arm_cmd_speed_dps_ = 30.0;
  bool arm_init_on_start_ = true;
  std::vector<double> arm_init_pose_deg_;
  double arm_init_speed_dps_ = 30.0;
  std::string host_ip_param_;
  double host_ip_period_s_ = 60.0;
  std::string host_ip_;

  std::string cmd_vel_topic_ = "cmd_vel";
  bool use_stamped_vel_ = false;
  double cmd_vel_timeout_ = 0.5;
  double max_vx_ = 0.8;
  double max_vy_ = 0.8;
  double max_wz_ = 4.0;
  double cmd_vel_rate_ = 20.0;
  double joint_states_rate_ = 20.0;

  int motor_timeout_ms_ = 500;
  int stream_imu_hz_ = 100;
  int stream_wheel_hz_ = 100;
  int stream_arm_hz_ = 50;
  int stream_status_hz_ = 10;
  int arm_scan_hz_ = 10;
  int request_timeout_ms_ = 200;

  // ---------------- 板级状态 ----------------
  BoardClient board_;
  std::mutex state_mutex_;
  WheelSample wheel_;
  ImuSample imu_;
  ArmSample arm_;
  StatusSample status_;
  bool have_wheel_ = false;
  bool have_imu_ = false;
  bool have_arm_ = false;
  bool have_status_ = false;

  // 里程计
  bool odom_init_ = false;
  int32_t last_ticks_[4] = {0, 0, 0, 0};
  uint32_t last_uptime_ms_ = 0;
  uint16_t boot_id_ = 0;
  double x_ = 0.0;
  double y_ = 0.0;
  double yaw_ = 0.0;

  // 速度指令
  std::mutex cmd_mutex_;
  double cmd_vx_ = 0.0;
  double cmd_vy_ = 0.0;
  double cmd_wz_ = 0.0;
  std::chrono::steady_clock::time_point last_cmd_steady_ {};
  bool has_cmd_ = false;
  std::atomic<bool> motors_enabled_ {true};   /* 固件上电即使能, 默认就绪 */
  std::atomic<int> motor_disabled_hits_ {0};
  std::atomic<bool> streams_configured_ {false};
  std::atomic<bool> shutting_down_ {false};
  std::atomic<uint64_t> goal_seq_ {0};
  std::atomic<bool> arm_action_busy_ {false};

  // 诊断
  bool imu_diag_valid_ = false;
  bool imu_dmp_ok_ = false;
  uint32_t imu_bad_norm_ = 0;
  uint16_t imu_fifo_err_ = 0;
  uint16_t imu_i2c_err_ = 0;
  float imu_gravity_dot_ = 0.0f;
  bool arm_cfg_pending_ = false;
  int8_t arm_cfg_last_save_rc_ = 0;
  uint8_t arm_cfg_scan_hz_ = 0;
  uint8_t arm_cfg_joint_count_ = 0;
  std::string fw_name_;
  uint32_t fw_version_ = 0;

  // 机械臂关节名 -> 固件关节号
  std::unordered_map<std::string, uint8_t> arm_index_;

  /** 固件里的关节标定副本(0x4E 拉取), 用来算中位和同步限位 */
  struct ArmCfgCache
  {
    bool valid = false;
    int16_t servo_id = 0;
    int16_t raw_min = 0;
    int16_t raw_max = 1000;
    double deg_min = 0.0;
    double deg_max = 240.0;
  };
  std::array<ArmCfgCache, 8> arm_cfg_;
  std::atomic<bool> arm_cfg_loaded_ {false};

  // ---------------- ROS 实体 ----------------
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_stamped_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr arm_cmd_sub_;

  rclcpp::TimerBase::SharedPtr startup_timer_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
  rclcpp::TimerBase::SharedPtr joint_timer_;
  rclcpp::TimerBase::SharedPtr slow_timer_;
  rclcpp::TimerBase::SharedPtr host_ip_timer_;

  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr arm_action_;

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_motors_enable_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr srv_arm_torque_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_clear_fault_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_emergency_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_reset_odom_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_arm_read_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_arm_defaults_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_imu_calibrate_;
  rclcpp::Service<ArmJointConfig>::SharedPtr srv_arm_config_;
  rclcpp::Service<ArmConfigStatus>::SharedPtr srv_arm_config_status_;
  rclcpp::Service<ArmJointRaw>::SharedPtr srv_arm_raw_;
  rclcpp::Service<ArmSetZero>::SharedPtr srv_arm_set_zero_;
  rclcpp::Service<ArmZero>::SharedPtr srv_arm_zero_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::mutex goal_threads_mutex_;
  std::vector<std::thread> goal_threads_;
};

}  // namespace chassis_driver