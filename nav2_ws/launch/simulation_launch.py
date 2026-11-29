#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model = LaunchConfiguration('model')
    generated_model = LaunchConfiguration('generated_model')

    generate_model = ExecuteProcess(
        cmd=['xacro', model, '-o', generated_model],
        output='screen',
    )
    gazebo = ExecuteProcess(
        cmd=[
            'ros2',
            'launch',
            'ros_gz_sim',
            'gz_sim.launch.py',
            'gz_args:=-r empty.sdf',
        ],
        output='screen',
    )
    spawn_robot = ExecuteProcess(
        cmd=[
            'ros2',
            'run',
            'ros_gz_sim',
            'create',
            '-file',
            generated_model,
            '-name',
            'simple_pickup',
            '-z',
            '0.055',
        ],
        output='screen',
    )
    odom_tf_publisher = ExecuteProcess(
        cmd=['python3', '/root/nav2_ws/odom_tf_publisher.py'],
        output='screen',
    )
    initial_pose_publisher = ExecuteProcess(
        cmd=['python3', '/root/nav2_ws/publish_initial_pose.py'],
        output='screen',
    )
    map_odom_publisher = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'map', '--child-frame-id', 'odom'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # The DiffDrive plugin publishes odom->base_link and the wheel
            # joints on Gazebo's /tf; Nav2 needs them in the ROS graph.
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value='/root/nav2_ws/urdf_modle/simple_car.xacro',
            description='Absolute path to the Xacro model',
        ),
        DeclareLaunchArgument(
            'generated_model',
            default_value='/tmp/simple_car.generated.sdf',
            description='Path for the expanded SDF model',
        ),
        gazebo,
        bridge,
        odom_tf_publisher,
        initial_pose_publisher,
        map_odom_publisher,
        RegisterEventHandler(
            OnProcessExit(
                target_action=generate_model,
                on_exit=[TimerAction(period=3.0, actions=[spawn_robot])],
            )
        ),
        generate_model,
    ])