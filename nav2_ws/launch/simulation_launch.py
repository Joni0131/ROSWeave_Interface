#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model = LaunchConfiguration('model')
    generated_model = LaunchConfiguration('generated_model')
    world = LaunchConfiguration('world')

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
            ['gz_args:=-r ', world],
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
            'target_car',
            '-z',
            '0.02',
        ],
        output='screen',
    )
    odom_tf_publisher = ExecuteProcess(
        cmd=['python3', '/root/nav2_ws/odom_tf_publisher.py'],
        output='screen',
    )
    initial_pose_publisher = ExecuteProcess(
        cmd=[
            'python3',
            '/root/nav2_ws/publish_initial_pose.py',
            '--ros-args',
            '-p',
            'use_sim_time:=true',
        ],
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
            # odom_tf_publisher.py turns /odom into odom -> base_footprint.
            # Gazebo's Ackermann plugin publishes its TF on /model/target_car/tf,
            # not /tf, so bridging /tf would only create a dead bridge.
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value='/root/nav2_ws/urdf_modle/target_car.xacro',
            description='Absolute path to the Xacro model',
        ),
        DeclareLaunchArgument(
            'generated_model',
            default_value='/tmp/target_car.generated.sdf',
            description='Path for the expanded SDF model',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='/root/nav2_ws/worlds/demo_world.sdf',
            description='Gazebo world that matches the Nav2 demo map',
        ),
        gazebo,
        bridge,
        odom_tf_publisher,
        initial_pose_publisher,
        RegisterEventHandler(
            OnProcessExit(
                target_action=generate_model,
                on_exit=[TimerAction(period=3.0, actions=[spawn_robot])],
            )
        ),
        generate_model,
    ])