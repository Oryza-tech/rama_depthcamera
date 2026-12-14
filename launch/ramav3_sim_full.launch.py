import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_name = 'rama_navigation'
    pkg_share = get_package_share_directory(pkg_name)
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    slam_toolbox_share = get_package_share_directory('slam_toolbox')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    # --- Path File Konfigurasi & URDF ---
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    gz_bridge_config = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')
    slam_params_file = os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml')
    nav2_params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    default_world = os.path.join(pkg_share, 'worlds', 'mapping_room.world')

    # --- Launch Arguments ---
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Path lengkap ke file .world / .sdf Gazebo',
    )
    spawn_x_arg = DeclareLaunchArgument('spawn_x', default_value='0.0')
    spawn_y_arg = DeclareLaunchArgument('spawn_y', default_value='0.0')
    spawn_yaw_arg = DeclareLaunchArgument('spawn_yaw', default_value='0.0')
    auto_follow_arg = DeclareLaunchArgument(
        'auto_follow',
        default_value='false',
        description='Jalankan human_follower_node otomatis (set false jika ingin tes manual dulu)',
    )

    world = LaunchConfiguration('world')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_yaw = LaunchConfiguration('spawn_yaw')
    auto_follow = LaunchConfiguration('auto_follow')

    # --- 1. Robot State Publisher (URDF Xacro RAMAV3) ---
    robot_description_content = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' use_ros2_control:=true',
            ' sim_mode:=true',
        ]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': True,
        }],
    )
    
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            os.path.join(pkg_share, '..'),
            ':',
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ],
    )

    # --- 2. Gazebo Sim (ROS 2 Jazzy) ---
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r -v 4 ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # --- 3. ROS-Gazebo Bridge (Clock, /scan_raw, Kamera D435) ---
    gz_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        parameters=[{
            'config_file': gz_bridge_config,
            'use_sim_time': True,
        }],
    )

    # --- 4. Spawn Entity RAMAV3 ke Gazebo (Jeda 2.0s) ---
    spawn_entity_node = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', '/robot_description',
            '-name', 'RAMAV3',
            '-x', spawn_x,
            '-y', spawn_y,
            '-z', '0.02',
            '-Y', spawn_yaw,
        ],
    )

    gz_plugin_path = SetEnvironmentVariable(
    name='GZ_SIM_SYSTEM_PLUGIN_PATH',
    value=[
        '/opt/ros/jazzy/lib:',
        os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
    ],
)

    delayed_spawn = TimerAction(
        period=2.0,
        actions=[spawn_entity_node],
    )

    # --- 5. Spawner ros2_control (Berantai setelah Spawn Selesai) ---
    joint_broad_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_broad', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    diff_cont_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_cont', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    start_joint_broad_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity_node,
            on_exit=[joint_broad_spawner],
        )
    )

    start_diff_cont_after_joint_broad = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_broad_spawner,
            on_exit=[diff_cont_spawner],
        )
    )

    # --- 6. Relay /cmd_vel <-> /diff_cont/cmd_vel_unstamped & /odom ---
    # (Menggunakan sim_topic_relay.py bawaan repo atau topic_tools relay)
    sim_topic_relay_node = Node(
        package=pkg_name,
        executable='sim_topic_relay.py',
        name='sim_topic_relay',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    # --- 7. Filter Pantulan Bodi 50cm x 57cm pada LiDAR ---
    scan_body_filter_node = Node(
        package=pkg_name,
        executable='scan_body_filter.py',
        name='scan_body_filter',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'input_topic': '/scan_raw',
            'output_topic': '/scan',
            'base_frame': 'base_footprint',
            'half_length_x': 0.30,
            'half_width_y': 0.265,
        }],
    )

    # --- 8. SLAM Toolbox + Nav2 + Vision Human Detector (Jeda 6.5s) ---
    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': 'true',
        }.items(),
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'params_file': nav2_params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
        }.items(),
    )

    human_detector_node = Node(
        package=pkg_name,
        executable='human_detector_node.py',
        name='human_detector_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'rgb_topic': '/camera/camera/color/image_raw',
            'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
            'camera_info_topic': '/camera/camera/color/camera_info',
        }],
    )

    human_follower_node = Node(
        package=pkg_name,
        executable='human_follower_node.py',
        name='human_follower_node',
        output='screen',
        condition=IfCondition(auto_follow),
        parameters=[{
            'use_sim_time': True,
            'standoff_distance': 1.15,
        }],
    )

    delayed_nav_and_vision = TimerAction(
        period=6.5,
        actions=[
            sim_topic_relay_node,
            scan_body_filter_node,
            slam_toolbox_launch,
            nav2_launch,
            human_detector_node,
            human_follower_node,
        ],
    )

    return LaunchDescription([
        gz_resource_path,
        world_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_yaw_arg,
        auto_follow_arg,
        robot_state_publisher_node,
        gazebo_launch,
        gz_bridge_node,
        delayed_spawn,
        start_joint_broad_after_spawn,
        start_diff_cont_after_joint_broad,
        delayed_nav_and_vision,
    ])