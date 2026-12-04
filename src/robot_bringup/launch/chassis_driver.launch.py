# Copyright 2026 kai01
#
# 底盘底座 launch: chassis_driver(硬件网关) + robot_state_publisher(URDF TF)。
# 从 chassis_driver 包迁移到 robot_bringup, 作为开机底座的一部分。
#
# TF 契约: 本 launch 默认 publish_odom_tf=false, odom->base_footprint 由 EKF
# (ekf.launch.py) 唯一发布。两者必须成对开机, 见 kaiser-chassis / kaiser-ekf 服务。
#
# 使能: 固件上电即使能, cmd_vel 无需先使能即可运动。~/motors_enable 服务仍可
#       显式关/开电机(关电机用于标定互锁或临时停机)。
# 注意: arm_init_on_start=true 时开机会把机械臂运动到初始化姿态, 需确认净空。

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = PathJoinSubstitution(
        [FindPackageShare('chassis_driver'), 'config', 'chassis_driver.yaml'])

    robot_description = ParameterValue(
        Command([
            'xacro ',
            PathJoinSubstitution(
                [FindPackageShare('kai01_description'), 'urdf', 'kai01.urdf.xacro']),
        ]),
        value_type=str)

    declare_port = DeclareLaunchArgument(
        'port', default_value='/dev/rrc_uart',
        description='控制板串口设备(不存在时会每 0.5 s 自动重试)')
    declare_odom_tf = DeclareLaunchArgument(
        'publish_odom_tf', default_value='false',
        description='是否由驱动发布 odom->base_footprint。用 EKF 时保持 false, 避免双 TF')

    driver = Node(
        package='chassis_driver',
        executable='chassis_driver_node',
        name='chassis_driver',
        output='screen',
        parameters=[
            params_file,
            {
                'port': LaunchConfiguration('port'),
                'publish_odom_tf': LaunchConfiguration('publish_odom_tf'),
            },
        ],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
    )

    # 驱动是硬件网关: 它一旦退出(崩溃/致命错误)就关闭整个 launch, 交给 systemd
    # Restart=always 整单元恢复。注意: 串口缺失时驱动只重连不退出, 不会触发重启循环。
    driver_required = RegisterEventHandler(
        OnProcessExit(
            target_action=driver,
            on_exit=[Shutdown(reason='chassis_driver exited; restarting base unit')],
        ))

    return LaunchDescription([
        declare_port,
        declare_odom_tf,
        driver,
        robot_state_publisher,
        driver_required,
    ])