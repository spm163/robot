from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import FindExecutable


def generate_launch_description():
    pkg_share = FindPackageShare("wall_climbing_robot_sim")
    use_sim_time = LaunchConfiguration("use_sim_time")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")

    world = PathJoinSubstitution([pkg_share, "worlds", "flat_ship_plate.world"])
    xacro_file = PathJoinSubstitution([pkg_share, "urdf", "wall_robot.urdf.xacro"])
    rviz_config = PathJoinSubstitution([pkg_share, "config", "rviz_config.rviz"])
    ekf_config = PathJoinSubstitution([pkg_share, "config", "ekf.yaml"])
    gazebo_launch = PathJoinSubstitution([FindPackageShare("gazebo_ros"), "launch", "gazebo.launch.py"])

    robot_description = Command([FindExecutable(name="xacro"), " ", xacro_file])

    common_geometry_params = {
        "use_sim_time": use_sim_time,
        "frame_id": "map",
        "plate_x_min": -4.0,
        "plate_x_max": 4.0,
        "plate_y_min": -2.5,
        "plate_y_max": 2.5,
        "coverage_x_min": -4.0,
        "coverage_x_max": 4.0,
        "coverage_y_min": -2.4,
        "coverage_y_max": 2.4,
        "track_spacing": 0.6,
        "obstacle_x": 1.5,
        "obstacle_y": 0.0,
        "obstacle_radius": 0.45,
        "robot_radius": 0.25,
        "safety_margin": 0.15,
    }

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={"world": world, "verbose": "true", "gui": gui}.items(),
        ),

        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "robot_description": robot_description,
            }],
        ),

        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            output="screen",
            arguments=[
                "-entity", "wall_climbing_robot",
                "-topic", "robot_description",
                "-x", "-3.6",
                "-y", "-2.0",
                "-z", "0.15",
                "-Y", "0.0",
            ],
        ),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_odom_tf",
            arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
            parameters=[{"use_sim_time": use_sim_time}],
        ),

        Node(
            package="wall_climbing_robot_sim",
            executable="s_path_generator",
            name="s_path_generator",
            output="screen",
            parameters=[common_geometry_params],
        ),

        Node(
            package="wall_climbing_robot_sim",
            executable="wheel_odom_node",
            name="wheel_odom_node",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "start_x": -3.6,
                "start_y": -2.0,
                "start_yaw": 0.0,
            }],
        ),

        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[ekf_config, {"use_sim_time": use_sim_time}],
        ),

        Node(
            package="wall_climbing_robot_sim",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "plate_x_min": -4.0,
                "plate_x_max": 4.0,
                "plate_y_min": -2.5,
                "plate_y_max": 2.5,
                "start_x": -3.6,
                "start_y": -2.0,
                "start_yaw": 0.0,
                "drive_speed": 0.18,
                "turn_gain": 0.8,
                "drive_heading_gain": 1.0,
                "yaw_tolerance": 0.04,
                "waypoint_tolerance": 0.10,
                "max_turn_speed": 0.35,
                "max_drive_angular_speed": 0.15,
                "pause_duration_sec": 0.3,
            }],
        ),

        Node(
            package="wall_climbing_robot_sim",
            executable="path_recorder",
            name="path_recorder",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "odom_topic": "/wheel/odom",
            }],
        ),

        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(rviz),
        ),
    ])
