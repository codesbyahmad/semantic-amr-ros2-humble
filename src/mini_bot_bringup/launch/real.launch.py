"""Real-robot bring-up for mini_bot (ESP32 micro-ROS base, no Gazebo).

The physical robot runs the ESP32 firmware in ``firmware/esp32_micro_ros`` that
publishes ``/bot_1/odom``, ``/bot_1/imu`` and subscribes ``/bot_1/cmd_vel`` on the
shared topic contract. This launch file starts the exact same ROS 2 Humble
upper stack as ``sim.launch.py`` with ``use_sim_time: false`` everywhere:

  robot_state_publisher (/bot_1, xacro use_sim:=false)
  mini_bot_control/launch/control.launch.py (use_sim:=false -> odom->base_footprint TF)
  SLAM Toolbox online-async, semantic_mapper, semantic_goal_server
  Nav2 servers + nav2_lifecycle_manager + fault_monitor
  optional frontier_explorer, RViz2 and micro-ROS agent

micro-ROS agent (optional, ``micro_ros_agent:=true``):
  serial : ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200 -v4
  udp4   : ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4
The ESP32 Wi-Fi firmware connects to the agent over UDP port 8888
(``set_microros_wifi_transports(ssid, pass, agent_ip, 8888)``).

Examples:
    ros2 launch mini_bot_bringup real.launch.py
    ros2 launch mini_bot_bringup real.launch.py micro_ros_agent:=true micro_ros_transport:=serial
    ros2 launch mini_bot_bringup real.launch.py micro_ros_agent:=true micro_ros_transport:=udp4
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

NAMESPACE = 'bot_1'
TF_REMAPPINGS = [
    ('/tf', '/bot_1/tf'),
    ('/tf_static', '/bot_1/tf_static'),
]


def generate_launch_description() -> LaunchDescription:
    # ------------------------------------------------------------ arguments
    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Start RViz2 with mini_bot_bringup/rviz/view_bot.rviz.',
    )
    declare_slam = DeclareLaunchArgument(
        'slam', default_value='true',
        description='Start SLAM Toolbox online-async mapping.',
    )
    declare_perception = DeclareLaunchArgument(
        'perception', default_value='true',
        description='Start the semantic_mapper node.',
    )
    declare_nav2 = DeclareLaunchArgument(
        'nav2', default_value='true',
        description='Start Nav2 servers, lifecycle manager and fault_monitor.',
    )
    declare_explore = DeclareLaunchArgument(
        'explore', default_value='false',
        description='Also start frontier_explorer (shares /bot_1/navigate_to_pose).',
    )
    declare_semantic_map_json = DeclareLaunchArgument(
        'semantic_map_json', default_value='semantic_map.json',
        description='Path of the semantic map JSON written by semantic_mapper.',
    )
    declare_micro_ros_agent = DeclareLaunchArgument(
        'micro_ros_agent', default_value='false',
        description=(
            'Start the micro-ROS agent from this launch file. Keep false if the '
            'agent is already running elsewhere (e.g. Docker or another terminal).'
        ),
    )
    declare_micro_ros_transport = DeclareLaunchArgument(
        'micro_ros_transport', default_value='serial',
        choices=['serial', 'udp4'],
        description='micro-ROS agent transport: serial (USB-UART) or udp4 (Wi-Fi).',
    )
    declare_micro_ros_device = DeclareLaunchArgument(
        'micro_ros_device', default_value='/dev/ttyUSB0',
        description='Serial device for micro_ros_agent serial transport.',
    )
    declare_micro_ros_baud = DeclareLaunchArgument(
        'micro_ros_baud', default_value='115200',
        description='Baud rate for micro_ros_agent serial transport.',
    )
    declare_micro_ros_port = DeclareLaunchArgument(
        'micro_ros_port', default_value='8888',
        description='UDP port for micro_ros_agent udp4 transport.',
    )

    rviz = LaunchConfiguration('rviz')
    slam = LaunchConfiguration('slam')
    perception = LaunchConfiguration('perception')
    nav2 = LaunchConfiguration('nav2')
    explore = LaunchConfiguration('explore')
    semantic_map_json = LaunchConfiguration('semantic_map_json')
    micro_ros_agent = LaunchConfiguration('micro_ros_agent')
    micro_ros_transport = LaunchConfiguration('micro_ros_transport')

    # ------------------------------------------------------ package resources
    description_share = FindPackageShare('mini_bot_description')
    control_share = FindPackageShare('mini_bot_control')
    slam_share = FindPackageShare('mini_bot_slam')
    nav_share = FindPackageShare('mini_bot_nav')
    bt_share = FindPackageShare('mini_bot_bt')
    bringup_share = FindPackageShare('mini_bot_bringup')

    # Robot description without ros2_control / Gazebo plugins.
    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution([description_share, 'urdf', 'mini_bot.urdf.xacro']),
            ' use_sim:=false',
        ]),
        value_type=str,
    )

    # ------------------------------------------------------- micro-ROS agent
    serial_agent_condition = IfCondition(PythonExpression([
        "'", micro_ros_agent, "' == 'true' and '",
        micro_ros_transport, "' == 'serial'",
    ]))
    udp_agent_condition = IfCondition(PythonExpression([
        "'", micro_ros_agent, "' == 'true' and '",
        micro_ros_transport, "' == 'udp4'",
    ]))

    micro_ros_agent_serial = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 'serial',
            '--dev', LaunchConfiguration('micro_ros_device'),
            '-b', LaunchConfiguration('micro_ros_baud'),
            '-v4',
        ],
        output='screen',
        condition=serial_agent_condition,
    )
    micro_ros_agent_udp = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'micro_ros_agent', 'micro_ros_agent', 'udp4',
            '--port', LaunchConfiguration('micro_ros_port'),
            '-v4',
        ],
        output='screen',
        condition=udp_agent_condition,
    )

    # ------------------------------------------------- robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
        remappings=TF_REMAPPINGS,
    )

    # Real mode: the ESP32 firmware subscribes /bot_1/cmd_vel directly, so
    # control.launch.py only starts odom_tf_broadcaster.py (odom -> base_footprint).
    control_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([control_share, 'launch', 'control.launch.py'])
        ),
        launch_arguments={'use_sim': 'false'}.items(),
    )

    # --------------------------------------------------------------- SLAM
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace=NAMESPACE,
        output='screen',
        parameters=[
            PathJoinSubstitution(
                [slam_share, 'config', 'slam_toolbox_online_async.yaml']
            ),
            {'use_sim_time': False},
        ],
        remappings=TF_REMAPPINGS + [
            ('/map', '/bot_1/map'),
            ('/map_metadata', '/bot_1/map_metadata'),
        ],
        condition=IfCondition(slam),
    )

    # ---------------------------------------------------------- perception
    semantic_mapper = Node(
        package='mini_bot_perception',
        executable='semantic_mapper',
        name='semantic_mapper',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'map_frame': 'map',
            'robot_base_frame': 'base_footprint',
            'camera_frame': 'camera_optical_frame',
            'output_json': ParameterValue(semantic_map_json, value_type=str),
            'mock_fallback': True,
        }],
        remappings=TF_REMAPPINGS,
        condition=IfCondition(perception),
    )

    semantic_goal_server = Node(
        package='mini_bot_nav',
        executable='semantic_goal_server',
        name='semantic_goal_server',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'map_frame': 'map',
            'robot_base_frame': 'base_footprint',
            'goal_standoff_m': 0.45,
        }],
        remappings=TF_REMAPPINGS,
    )

    frontier_explorer = Node(
        package='mini_bot_slam',
        executable='frontier_explorer',
        name='frontier_explorer',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'map_topic': 'map',
            'navigate_action': 'navigate_to_pose',
            'map_frame': 'map',
            'robot_base_frame': 'base_footprint',
        }],
        remappings=TF_REMAPPINGS,
        condition=IfCondition(explore),
    )

    # ----------------------------------------------------------------- Nav2
    configured_nav2_params = RewrittenYaml(
        source_file=PathJoinSubstitution(
            [nav_share, 'config', 'nav2_params.yaml']
        ),
        param_rewrites={'use_sim_time': 'False'},
        convert_types=True,
    )
    bt_xml = PathJoinSubstitution(
        [bt_share, 'behavior_trees', 'explore_and_recover.xml']
    )
    nav2_condition = IfCondition(nav2)

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        namespace=NAMESPACE,
        output='screen',
        parameters=[configured_nav2_params],
        remappings=TF_REMAPPINGS,
        condition=nav2_condition,
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        namespace=NAMESPACE,
        output='screen',
        parameters=[configured_nav2_params],
        remappings=TF_REMAPPINGS,
        condition=nav2_condition,
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        namespace=NAMESPACE,
        output='screen',
        parameters=[configured_nav2_params],
        remappings=TF_REMAPPINGS,
        condition=nav2_condition,
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        namespace=NAMESPACE,
        output='screen',
        parameters=[
            configured_nav2_params,
            {'default_nav_to_pose_bt_xml': ParameterValue(bt_xml, value_type=str)},
        ],
        remappings=TF_REMAPPINGS,
        condition=nav2_condition,
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'bond_timeout': 0.0,
            'node_names': [
                'controller_server',
                'planner_server',
                'behavior_server',
                'bt_navigator',
                'fault_monitor',
            ],
        }],
        condition=nav2_condition,
    )

    fault_monitor = Node(
        package='mini_bot_bt',
        executable='fault_monitor_node',
        name='fault_monitor',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'scan_topic': 'scan',
            'odom_topic': 'odom',
            'scan_timeout_sec': 1.5,
            'odom_timeout_sec': 1.5,
            'watchdog_period_sec': 0.5,
            'startup_grace_sec': 5.0,
            'auto_bag_record': True,
            'bag_trigger_dir': 'fault_bags',
            'bag_duration_sec': 15,
            'bag_min_interval_sec': 30.0,
            'bag_topics': [
                '/bot_1/scan',
                '/bot_1/odom',
                '/bot_1/imu',
                '/bot_1/cmd_vel',
                '/bot_1/tf',
                '/bot_1/tf_static',
                '/bot_1/plan',
                '/bot_1/fault_monitor/status',
            ],
        }],
        condition=nav2_condition,
    )

    # ----------------------------------------------------------------- RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=NAMESPACE,
        output='screen',
        arguments=[
            '-d',
            PathJoinSubstitution([bringup_share, 'rviz', 'view_bot.rviz']),
        ],
        parameters=[{'use_sim_time': False}],
        remappings=TF_REMAPPINGS,
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetEnvironmentVariable('LP_NUM_THREADS', '1'),
        declare_rviz,
        declare_slam,
        declare_perception,
        declare_nav2,
        declare_explore,
        declare_semantic_map_json,
        declare_micro_ros_agent,
        declare_micro_ros_transport,
        declare_micro_ros_device,
        declare_micro_ros_baud,
        declare_micro_ros_port,
        micro_ros_agent_serial,
        micro_ros_agent_udp,
        robot_state_publisher,
        control_include,
        slam_node,
        semantic_mapper,
        semantic_goal_server,
        frontier_explorer,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        lifecycle_manager,
        fault_monitor,
        rviz_node,
    ])
