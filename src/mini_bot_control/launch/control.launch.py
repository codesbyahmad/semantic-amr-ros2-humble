"""Control bring-up for mini_bot.

Mode selection (use_sim):
  true  (default) : spawn joint_state_broadcaster + diff_drive_controller on the
                    simulation controller_manager (/bot_1/controller_manager) and
                    relay /bot_1/cmd_vel (Twist) to
                    /bot_1/diff_drive_controller/cmd_vel_unstamped.
  false           : real robot mode; ESP32 micro-ROS firmware subscribes directly to
                    /bot_1/cmd_vel, so this file only starts odom_tf_broadcaster.py
                    to publish the odom -> base_footprint TF from /bot_1/odom.

All nodes live in namespace /bot_1; TF topics are isolated to /bot_1/tf and
/bot_1/tf_static.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAMESPACE = 'bot_1'


def generate_launch_description() -> LaunchDescription:
    use_sim = LaunchConfiguration('use_sim')

    declare_use_sim = DeclareLaunchArgument(
        'use_sim',
        default_value='true',
        description='Use simulated ros2_control controllers (true) or real micro-ROS base (false).',
    )

    cmd_vel_relay = Node(
        package='topic_tools',
        executable='relay',
        name='cmd_vel_relay',
        namespace=NAMESPACE,
        output='screen',
        arguments=[
            '/bot_1/cmd_vel',
            '/bot_1/diff_drive_controller/cmd_vel_unstamped',
        ],
        condition=IfCondition(use_sim),
    )

    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        name='controller_spawner',
        namespace=NAMESPACE,
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            'diff_drive_controller',
            '--controller-manager',
            '/bot_1/controller_manager',
            '--controller-manager-timeout',
            '60',
            '--switch-timeout',
            '10',
        ],
        condition=IfCondition(use_sim),
    )

    odom_tf_broadcaster = Node(
        package='mini_bot_control',
        executable='odom_tf_broadcaster.py',
        name='odom_tf_broadcaster',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{'use_sim_time': False}],
        remappings=[
            ('/tf', '/bot_1/tf'),
            ('/tf_static', '/bot_1/tf_static'),
        ],
        condition=UnlessCondition(use_sim),
    )

    return LaunchDescription([
        declare_use_sim,
        cmd_vel_relay,
        controller_spawner,
        odom_tf_broadcaster,
    ])
