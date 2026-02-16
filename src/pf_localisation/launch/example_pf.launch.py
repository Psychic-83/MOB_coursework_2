import os
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    socspioneer_p = get_package_share_directory("socspioneer")
    pf_p = get_package_share_directory("pf_localisation")

    # Arguments
    world_path = DeclareLaunchArgument(
        name="world_path",
        default_value=os.path.join(pf_p, "data", "sim_data", "meeting.world")
    )

    map_path = DeclareLaunchArgument(
        name="map_path",
        default_value=os.path.join(socspioneer_p, "data", "meeting.yaml")    
    )

    # 1. Lifecycle Manager - Only managing map_server for bag use
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        parameters=[{"node_names": ["amcl","map_server"], "autostart": True, "use_sim_time": True}],
        arguments=['--ros-args', '--log-level', 'ERROR']
    )
    # 3. AMCL Node (Standard Nav2 Defaults)
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'scan_topic': '/base_scan',   # The only thing you might need to check
            'min_particles': 500,
            'max_particles': 2000,
            'robot_model_type': "nav2_amcl::DifferentialMotionModel",
            'set_initial_pose': False,    # You will still provide it via RViz
        }]
    )
    # 2. Map Server - FIXED SYNTAX (Colon instead of comma)
    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        parameters=[{"yaml_filename": LaunchConfiguration('map_path'), "use_sim_time": True}],
        arguments=['--ros-args', '--log-level', 'ERROR']
    )

    # 3. Stage Simulator
    stage_ros2 = Node(
        package="stage_ros2",
        executable="stage_ros2",
        parameters=[{"world_file": os.path.join(pf_p, "data", "sim_data", "meeting.world"), "use_sim_time": True}],
        arguments=['--ros-args', '--log-level', 'ERROR']
    )
    
    # 4. Socspioneer Launch
    socspioneer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(socspioneer_p, 'launch', 'stage.launch.py')),
        launch_arguments=[('map_path', LaunchConfiguration('map_path')),
                          ('world_path', LaunchConfiguration('world_path'))])
    
    # 5. Keyboard Teleop
    socspioneer_key = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(socspioneer_p, 'launch', 'keyboard_teleop.launch.py'))
    )

    # 6. RViz2
    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        parameters=[{"use_sim_time": True}],
        arguments=["-d", os.path.join(socspioneer_p, "config", "map_view.rviz"), 
                   '--ros-args', '--log-level', 'ERROR']
    )

    # 7. Your Particle Filter Node
    pf_localisation = Node(
        package="pf_localisation",
        executable="node.py",
        parameters=[{"use_sim_time": True}]
    )

    ld = LaunchDescription()
    
    # Add Arguments
    ld.add_action(world_path)
    ld.add_action(map_path)
    
    # --- ACTIVE FOR BAG PLAYBACK ---
    ld.add_action(map_server)
    ld.add_action(stage_ros2)
    ld.add_action(rviz2)
    ld.add_action(lifecycle_manager)
    ld.add_action(amcl)

    # ld.add_action(pf_localisation)

    # --- COMMENTED OUT (Uncomment only if NOT playing a bag) ---

    # ld.add_action(socspioneer)
    # ld.add_action(socspioneer_key)

    return ld