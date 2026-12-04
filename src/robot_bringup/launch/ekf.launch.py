# Copyright 2026 kai01
#
# EKF 状态估计 launch: robot_localization ekf_node。
# 从遗留的 robot_control.launch.py(ros2_control 路线)迁出, 改为与 chassis_driver
# 路线配套。输入 /odom_raw(轮 vx/vy) + /imu/data(yaw 角速度), 输出 /odom 并唯一
# 发布 odom->base_footprint TF。
#
# 进程独立: 由 kaiser-ekf.service 单独保活, 崩溃秒级自愈, 不拖累底盘串口。
# 排序在 kaiser-chassis.service 之后; EKF 容忍输入暂缺, 驱动上报后自动收敛。

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declare_ekf_config = DeclareLaunchArgument(
        'ekf_config',
        default_value=PathJoinSubstitution(
            [FindPackageShare('robot_bringup'), 'config', 'ekf.yaml']),
        description='robot_localization EKF 参数文件')

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[LaunchConfiguration('ekf_config')],
        remappings=[('odometry/filtered', '/odom')],
    )

    # EKF 退出即关闭 launch, 由 kaiser-ekf.service Restart=always 秒级自愈,
    # 不影响底盘串口(进程独立)。
    ekf_required = RegisterEventHandler(
        OnProcessExit(
            target_action=ekf_node,
            on_exit=[Shutdown(reason='ekf_filter_node exited; restarting ekf unit')],
        ))

    return LaunchDescription([
        declare_ekf_config,
        ekf_node,
        ekf_required,
    ])