import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    urdf_path = os.path.join(get_package_share_directory('goaway_description'), 'urdf', 'go2.urdf')
    with open(urdf_path) as f:
        robot_description = f.read()

    log_dir = DeclareLaunchArgument(
        'locomotion_log_dir', default_value='/home/htxgrrt/.htxgrrt/logs/goaway_locomotion')
    fastlio_mapping = DeclareLaunchArgument('fastlio_mapping', default_value='false')
    height_map_arg = DeclareLaunchArgument('height_map', default_value='true')
    # legs: odom from the legs + IMU only; fused: FAST_LIO pulls it into place
    odom_source_arg = DeclareLaunchArgument('odom_source', default_value='legs')
    nav2_arg = DeclareLaunchArgument('nav2', default_value='true')
    # Not 'mapping': the FAST_LIO include sets that launch configuration for the whole launch
    mapping_arg = DeclareLaunchArgument('slam_mapping', default_value='true')
    maps_dir_arg = DeclareLaunchArgument('maps_dir', default_value='~/.htxgrrt/maps')
    # bootup.env (compose env_file): this robot's fleet id and the C2 link
    robot_id_arg = DeclareLaunchArgument(
        'robot_id', default_value=EnvironmentVariable('ROBOT_ID', default_value='go2_01'))
    c2_bypass_arg = DeclareLaunchArgument(
        'c2_bypass', default_value=EnvironmentVariable('C2_BYPASS', default_value='0'))
    c2_cameras_arg = DeclareLaunchArgument(
        'c2_cameras', default_value=EnvironmentVariable('C2_CAMERAS', default_value=''))
    # goaway_camera, bootup.env: turn these down for a slow link
    camera_fps_arg = DeclareLaunchArgument(
        'camera_fps', default_value=EnvironmentVariable('CAMERA_FPS', default_value='10'))
    camera_quality_arg = DeclareLaunchArgument(
        'camera_jpeg_quality',
        default_value=EnvironmentVariable('CAMERA_JPEG_QUALITY', default_value='50'))
    # Missions: which skills need more than the robot itself (va, sound), where they are kept, and
    # the video analytics container
    robot_skills_arg = DeclareLaunchArgument(
        'robot_skills', default_value=EnvironmentVariable('ROBOT_SKILLS', default_value='va'))
    missions_dir_arg = DeclareLaunchArgument(
        'missions_dir',
        default_value=EnvironmentVariable('MISSIONS_DIR', default_value='~/.htxgrrt/missions'))
    va_url_arg = DeclareLaunchArgument(
        'va_url',
        default_value=EnvironmentVariable('VA_URL', default_value='http://127.0.0.1:8090'))

    # websocket on port 9090 for Foxglove / web UIs (also starts rosapi). respawn (both nodes)
    # is what lets the reboot manager restart a wedged rosbridge with a SIGINT alone.
    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(
            get_package_share_directory('rosbridge_server'),
            'launch', 'rosbridge_websocket_launch.xml')),
        launch_arguments={'respawn': 'true'}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen')

    # /lf/lowstate -> /joint_states
    quadruped_controller = Node(
        package='goaway_quadruped_controller',
        executable='goaway_quadruped_controller_node',
        parameters=[{'robot_id': ParameterValue(LaunchConfiguration('robot_id'), value_type=str)}],
        output='screen')

    # Locomotion FSM: an SDK program, not a ROS node (ExecuteProcess: it rejects --ros-args).
    # Starts in Off (no motor commands); damps before exiting on shutdown.
    locomotion = ExecuteProcess(
        cmd=[os.path.join(get_package_prefix('goaway_locomotion'),
                          'lib', 'goaway_locomotion', 'goaway_locomotion_node'),
             '--network', EnvironmentVariable('GOAWAY_IFACE', default_value=''),
             '--log', '--log_dir', LaunchConfiguration('locomotion_log_dir')],
        name='goaway_locomotion_node',
        output='screen',
        respawn=True,
        respawn_delay=2.0)

    # Always on, so it is ready when Unitree's odom stops (HTX).
    fastlio = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(
            get_package_share_directory('goaway_master'), 'launch', 'fastlio_mapping.launch.py')),
        launch_arguments={'mapping': LaunchConfiguration('fastlio_mapping')}.items())

    # odom -> base_footprint -> base_link, and odom -> camera_init (FAST_LIO's frame)
    odometry = Node(
        package='goaway_odometry',
        executable='goaway_odometry_node',
        parameters=[{'odom_source': LaunchConfiguration('odom_source')}],
        output='screen')

    # Height scan for the walk policy (/height_scan), with markers for Lichtblick
    height_map = Node(
        package='goaway_locomotion',
        executable='height_map_node',
        parameters=[os.path.join(
            get_package_share_directory('goaway_master'), 'config', 'goaway_height_map.yaml')],
        condition=IfCondition(LaunchConfiguration('height_map')),
        output='screen')

    # /utlidar/cloud without the robot's body and legs -> /utlidar/cloud_filtered (costmap)
    lidar_self_filter = Node(
        package='pcl_ros',
        executable='filter_crop_box_node',
        name='lidar_self_filter',
        parameters=[os.path.join(
            get_package_share_directory('goaway_master'), 'config', 'goaway_lidar_filter.yaml')],
        remappings=[('input', '/utlidar/cloud'), ('output', '/utlidar/cloud_filtered')],
        respawn=True,
        respawn_delay=2.0,
        output='screen')

    # /utlidar/cloud_filtered stacked in odom -> /utlidar/scan (AMCL) + /utlidar/cloud_accumulated
    cloud_accumulator = Node(
        package='mapping_utils',
        executable='cloud_accumulator_node',
        name='cloud_accumulator',
        parameters=[os.path.join(
            get_package_share_directory('goaway_master'), 'config', 'goaway_scan.yaml')],
        respawn=True,
        respawn_delay=2.0,
        output='screen')

    # nav2 (bringup -> localization + navigation): the UI's safety teleop (assisted_teleop on the
    # local costmap), AMCL on /utlidar/scan, goals from Lichtblick. Blank startup map until mapping.
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('goaway_master'), 'launch', 'bringup.launch.py')),
        condition=IfCondition(LaunchConfiguration('nav2')))

    # Navigation on saved maps, with nav2.
    # localization_manager: /map_load, /relocalize, Lichtblick's /lichtblick_initialpose
    localization_manager = Node(
        package='localization_manager',
        executable='localization_manager_node',
        name='localization_manager',
        parameters=[{'maps_dir': LaunchConfiguration('maps_dir')}],
        condition=IfCondition(LaunchConfiguration('nav2')),
        output='screen')

    # goaway_yasmin: the navigation state machine, Lichtblick's /lichtblick_navgoal, /cancel_goal.
    # No name=: it would rename both nodes in its process (YasminNode, BasicNavigator) alike.
    goaway_yasmin = Node(
        package='goaway_yasmin',
        executable='goaway_yasmin_node',
        condition=IfCondition(LaunchConfiguration('nav2')),
        output='screen')

    # navplan_processor: /navigation_plan checked, cut into one segment per map, then /execute_route
    navplan_processor = Node(
        package='navplan_processor',
        executable='navplan_processor_node',
        name='navplan_processor',
        parameters=[{'maps_dir': LaunchConfiguration('maps_dir')}],
        condition=IfCondition(LaunchConfiguration('nav2')),
        output='screen')

    # goaway_docking: short, exact moves (/docking), refused while a route or mission is open
    goaway_docking = Node(
        package='goaway_docking',
        executable='goaway_docking_node',
        name='goaway_docking',
        parameters=[os.path.join(
            get_package_share_directory('goaway_master'), 'config', 'goaway_docking.yaml')],
        condition=IfCondition(LaunchConfiguration('nav2')),
        respawn=True,
        respawn_delay=2.0,
        output='screen')

    # map_manager: maps/c2/ (C2 maps), /graph_maps_hash, /map_manager/sync_c2_maps
    map_manager = Node(
        package='map_manager',
        executable='map_manager_node',
        name='map_manager',
        parameters=[{'maps_dir': LaunchConfiguration('maps_dir')}],
        output='screen')

    # robot_agent: the C2 handshake (/c2_status); goaway_yasmin waits for it in INITIALIZING
    robot_agent = Node(
        package='htxgrrt_robot_agent',
        executable='robot_agent',
        name='robot_agent',
        additional_env={'C2_BYPASS': LaunchConfiguration('c2_bypass'),
                        'ROBOT_ID': LaunchConfiguration('robot_id'),
                        'C2_CAMERAS': LaunchConfiguration('c2_cameras'),
                        'ROBOT_SKILLS': LaunchConfiguration('robot_skills')},
        respawn=True,
        respawn_delay=2.0,
        output='screen')

    # mission_executor: runs C2's missions, connected or not; robot_agent is its link to C2
    mission_executor = Node(
        package='htxgrrt_robot_agent',
        executable='mission_executor',
        name='mission_executor',
        additional_env={'ROBOT_SKILLS': LaunchConfiguration('robot_skills'),
                        'MISSIONS_DIR': LaunchConfiguration('missions_dir')},
        respawn=True,
        respawn_delay=2.0,
        output='screen')

    # va_manager: asks the video analytics container over HTTP while a mission has it on
    va_manager = Node(
        package='va_manager',
        executable='va_manager_node',
        name='va_manager',
        additional_env={'VA_URL': LaunchConfiguration('va_url')},
        respawn=True,
        respawn_delay=2.0,
        output='screen')

    # The Go2's front camera: /frontvideostream -> /front_cam/compressed, and pictures for the C2's
    # live view. Idle until someone watches.
    camera = Node(
        package='goaway_camera',
        executable='goaway_camera_node',
        name='goaway_camera',
        parameters=[{
            'fps': ParameterValue(LaunchConfiguration('camera_fps'), value_type=float),
            'jpeg_quality': ParameterValue(
                LaunchConfiguration('camera_jpeg_quality'), value_type=int)}],
        respawn=True,
        respawn_delay=2.0,
        output='screen')

    # Mapping sessions (slam_toolbox, idle until ~/start_mapping): maps in ~/.htxgrrt/maps
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('goaway_master'), 'launch', 'mapping.launch.py')),
        launch_arguments={'maps_dir': LaunchConfiguration('maps_dir')}.items(),
        condition=IfCondition(LaunchConfiguration('slam_mapping')))

    # Arguments first: a Node reads its LaunchConfigurations when it runs, in list order
    return LaunchDescription([
        log_dir, fastlio_mapping, height_map_arg, odom_source_arg, nav2_arg, mapping_arg,
        maps_dir_arg,
        robot_id_arg, c2_bypass_arg, c2_cameras_arg, camera_fps_arg, camera_quality_arg,
        robot_skills_arg, missions_dir_arg, va_url_arg,
        rosbridge, robot_state_publisher, quadruped_controller, locomotion, fastlio, odometry,
        height_map, lidar_self_filter, cloud_accumulator, nav2,
        localization_manager, goaway_yasmin, navplan_processor, goaway_docking, map_manager,
        robot_agent, mission_executor, va_manager, camera,
        mapping])
