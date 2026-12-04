import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    urdf_file_name = 'kai01.urdf.xacro'
    pkg_dir = get_package_share_directory('kai01_description')
    urdf = os.path.join(pkg_dir, 'urdf', urdf_file_name)
    rviz_config_file = os.path.join(pkg_dir, 'rviz', 'display.rviz')

    # 关键点：robot_description 是 URDF 文本（字符串）。
    # launch_ros 在解析参数时会先尝试按 YAML 解析，而 URDF 里的
    # 「<param name="serial_port">/dev/robot_board</param>」这类写法
    # 恰好是合法的「key: value」片段，会被误判成 YAML 导致解析失败。
    # 因此必须显式声明 value_type=str。
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', urdf]),
        value_type=str,
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        remappings=[('/joint_states', 'joint_states')],
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
        arguments=[urdf],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen',
    )

    return LaunchDescription([
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        rviz_node,
    ])