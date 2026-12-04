// Copyright 2026 kai01
#include <memory>

#include "chassis_driver/chassis_driver_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<chassis_driver::ChassisDriverNode>();

  // 服务/action 里会阻塞等串口应答, 用多线程 executor 免得卡住话题回调
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}