"""Full simulation bring-up for mini_bot (ROS 2 Humble + Gazebo Classic 11).

Everything runs in namespace ``/bot_1`` and TF is isolated on ``/bot_1/tf`` and
``/bot_1/tf_static`` (every node remaps ``/tf`` and ``/tf_static``). The
canonical topic contract is identical to ``real.launch.py``:

  /bot_1/scan, /bot_1/odom, /bot_1/imu, /bot_1/cmd_vel,
  /bot_1/camera/image_raw, /bot_1/camera/camera_info,
  /bot_1/map, /bot_1/semantic_map, /bot_1/joint_states,
  /bot_1/fault_monitor/status, /bot_1/resolve_semantic_goal (action),
  /bot_1/navigate_to_pose (action), /bot_1/get_semantic_object (service).

Start-up sequence:
  1. gzserver (``arena.world``) + optional gzclient (``gui:=true``).
  2. ``robot_state_publisher`` in ``/bot_1`` (publishes ``/bot_1/robot_description``
     and the static/dynamic robot TF on ``/bot_1/tf`` and ``/bot_1/tf_static``).
  3. ``spawn_entity.py`` spawns ``mini_bot`` from ``/bot_1/robot_description``;
     ``gazebo_ros2_control`` then creates ``/bot_1/controller_manager``.
  4. ``mini_bot_control/launch/control.launch.py`` (``use_sim:=true``) loads
     ``joint_state_broadcaster`` + ``diff_drive_controller`` and relays
     ``/bot_1/cmd_vel`` -> ``/bot_1/diff_drive_controller/cmd_vel_unstamped``.
  5. SLAM Toolbox (online async) -> ``/bot_1/map`` and TF ``map -> odom``.
  6. ``semantic_mapper`` -> ``/bot_1/semantic_map`` + ``semantic_map.json``.
  7. Nav2 (controller_server, planner_server, behavior_server, bt_navigator)
     plus ``nav2_lifecycle_manager`` (autostart, bond_timeout 0.0) which also
     configures/activates ``fault_monitor``.
  8. ``semantic_goal_server`` -> ``/bot_1/resolve_semantic_goal``.
  9. Optional ``frontier_explorer`` (``explore:=true``) and RViz2
     (``rviz:=true``).

Example:
    ros2 launch mini_bot_bringup sim.launch.py
    ros2 launch mini_bot_bringup sim.launch.py gui:=false rviz:=false explore:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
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
    declare_gui = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Start the Gazebo Classic client (gzclient).',
    )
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
        description=(
            'Also start frontier_explorer. Keep false when using semantic goals '
            'because both clients share /bot_1/navigate_to_pose.'
        ),
    )
    declare_world = DeclareLaunchArgument(
        'world',
        default_value=PathJoinSubstitution(
            [FindPackageShare('mini_bot_bringup'), 'worlds', 'arena.world']
        ),
        description='Gazebo world file passed to gzserver.',
    )
    declare_semantic_map_json = DeclareLaunchArgument(
        'semantic_map_json', default_value='semantic_map.json',
        description=(
            'Path of the semantic map JSON written by semantic_mapper '
            '(relative paths resolve against the launch working directory).'
        ),
    )

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    slam = LaunchConfiguration('slam')
    perception = LaunchConfiguration('perception')
    explore = LaunchConfiguration('explore')
    nav2 = LaunchConfiguration('nav2')
    world = LaunchConfiguration('world')
    semantic_map_json = LaunchConfiguration('semantic_map_json')

    # ------------------------------------------------------ package resources
    description_share = FindPackageShare('mini_bot_description')
    control_share = FindPackageShare('mini_bot_control')
    slam_share = FindPackageShare('mini_bot_slam')
    nav_share = FindPackageShare('mini_bot_nav')
    bt_share = FindPackageShare('mini_bot_bt')
    bringup_share = FindPackageShare('mini_bot_bringup')
    gazebo_share = FindPackageShare('gazebo_ros')

    # Robot description (use_sim:=true adds ros2_control + Gazebo plugins).
    # Strip XML comments from xacro output to work around Humble's
    # gazebo_ros2_control passing robot_description through rcl_parse_arguments
    # (punctuation like ';', ',' or ':=' in comments triggers arguments.c:343).
    _strip_comments_py = (
        "import re, subprocess, sys; "
        "xml = subprocess.check_output(sys.argv[1:], text=True); "
        "sys.stdout.write(re.sub(r'<!--.*?-->', '', xml, flags=re.S))"
    )
    robot_description = ParameterValue(
        Command([
            FindExecutable(name='python3'), ' -c ', '"', _strip_comments_py, '" ',
            FindExecutable(name='xacro'), ' ',
            PathJoinSubstitution([description_share, 'urdf', 'mini_bot.urdf.xacro']),
            ' use_sim:=true controllers_yaml:=',
            PathJoinSubstitution([control_share, 'config', 'diff_drive_controller.yaml']),
        ]),
        value_type=str,
    )

    # ---------------------------------------------------------- Gazebo Classic
    # gazebo_ros/launch/gazebo.launch.py does not declare a `world` argument, so
    # gzserver.launch.py (which declares `world`) is included directly and
    # gzclient.launch.py is included conditionally on `gui`.
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo_share, 'launch', 'gzserver.launch.py'])
        ),
        launch_arguments={'world': world}.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo_share, 'launch', 'gzclient.launch.py'])
        ),
        condition=IfCondition(gui),
    )

    # ------------------------------------------------- robot state + spawning
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        remappings=TF_REMAPPINGS,
    )

    # NOTE: spawn_entity.py must stay in the root namespace because it calls the
    # relative service "<gazebo_namespace>/spawn_entity" -> "/spawn_entity".
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_mini_bot',
        output='screen',
        arguments=[
            '-entity', 'mini_bot',
            '-topic', '/bot_1/robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.01',
            '-Y', '0.0',
            '-timeout', '60.0',
        ],
    )

    # ros2_control: spawner waits for /bot_1/controller_manager, loads
    # joint_state_broadcaster + diff_drive_controller, and relays /bot_1/cmd_vel.
    control_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([control_share, 'launch', 'control.launch.py'])
        ),
        launch_arguments={'use_sim': 'true'}.items(),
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
            {'use_sim_time': True},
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
            'use_sim_time': True,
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
            'use_sim_time': True,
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
            'use_sim_time': True,
            'map_topic': 'map',
            'navigate_action': 'navigate_to_pose',
            'map_frame': 'map',
            'robot_base_frame': 'base_footprint',
        }],
        remappings=TF_REMAPPINGS,
        condition=IfCondition(explore),
    )

    # ----------------------------------------------------------------- Nav2
    # RewrittenYaml rewrites every `use_sim_time` leaf and converts the string
    # to a real boolean; the child costmap nodes started by controller_server
    # and planner_server inherit the same --params-file.
    configured_nav2_params = RewrittenYaml(
        source_file=PathJoinSubstitution(
            [nav_share, 'config', 'nav2_params.yaml']
        ),
        param_rewrites={'use_sim_time': 'True'},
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

    # The lifecycle manager configures + activates the four Nav2 servers and
    # the plain rclcpp_lifecycle fault_monitor. bond_timeout: 0.0 disables bond
    # monitoring, which is required because fault_monitor does not create a
    # bond (and avoids false respawns while fault experiments are running).
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        namespace=NAMESPACE,
        output='screen',
        parameters=[{
            'use_sim_time': True,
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
            'use_sim_time': True,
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
        parameters=[{'use_sim_time': True}],
        remappings=TF_REMAPPINGS,
        condition=IfCondition(rviz),
    )

    # Ensure Gazebo Classic (gzserver AND gzclient) resolves model://mini_bot_description/meshes/*.stl.
    # URDF package:// URIs are converted to model:// by sdformat, which searches GAZEBO_MODEL_PATH.
    description_share_parent = os.path.dirname(
        get_package_share_directory('mini_bot_description')
    )
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    model_path_parts = [
        p for p in (
            description_share_parent,
            '/usr/share/gazebo-11/models',
            *existing_model_path.split(os.pathsep),
        ) if p
    ]
    gazebo_model_path = os.pathsep.join(dict.fromkeys(model_path_parts))

    return LaunchDescription([
        # Rendering & startup stability guards for Ubuntu 22.04 (GNOME Wayland + Mesa LLVMpipe):
        # - GAZEBO_MODEL_PATH lets gzserver/gzclient load all mini_bot STL meshes.
        # - GAZEBO_MODEL_DATABASE_URI="" prevents gzclient hanging on the EOL model database.
        # - QT_QPA_PLATFORM=xcb avoids Wayland/XWayland Qt glitches in gzclient and rviz2.
        # - LP_NUM_THREADS=1 prevents Mesa 23.2 swrast_dri.so malloc_consolidate() SIGABRT crashes
        #   in Ogre when LIBGL_ALWAYS_SOFTWARE=1 is active (e.g. VMware VMs).
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        SetEnvironmentVariable('LP_NUM_THREADS', '1'),
        declare_gui,
        declare_rviz,
        declare_slam,
        declare_perception,
        declare_nav2,
        declare_explore,
        declare_world,
        declare_semantic_map_json,
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_entity,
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
