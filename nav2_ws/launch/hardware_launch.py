#!/usr/bin/env python3
"""Hardware bring-up: real car instead of Gazebo.

Starts the same robot model as the demo, plus the hardware bridge that turns
the ROSWeave servo topics into /odom, /joint_states and TF.  Nav2 is optional
so the car can be driven with teleop before a map and the N10 exist.

    ros2 launch hardware_launch.py                 # model + bridge + RViz
    ros2 launch hardware_launch.py nav2:=true      # + Nav2 (needs /scan + map)
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    model = LaunchConfiguration('model')
    bridge_params = LaunchConfiguration('bridge_params')
    rviz_config = LaunchConfiguration('rvizconfig')
    rviz = LaunchConfiguration('rviz')
    nav2 = LaunchConfiguration('nav2')
    slam = LaunchConfiguration('slam')
    explore = LaunchConfiguration('explore')
    explore_params = LaunchConfiguration('explore_params')
    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # nav2_bringup feeds `slam` into a Python expression, which needs Python
    # booleans.  Normalise so both `slam:=true` and `slam:=True` work.
    slam_bool = PythonExpression([
        "'", slam, "'", ".strip().lower() in ('true', '1')",
    ])

    # The real car tops out near 0.09 m/s.  Override the speed limit only for
    # the hardware launch; the shared sim config keeps its faster demo values.
    nav2_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'vx_max': '0.09',
            'vx_min': '-0.09',
        },
        convert_types=True,
    )

    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
    )

    # The bridge owns /joint_states and odom -> base_footprint, so neither
    # joint_state_publisher nor odom_tf_publisher is started here.
    bridge = ExecuteProcess(
        cmd=[
            'python3', '/root/nav2_ws/hardware_bridge.py',
            '--ros-args',
            '--params-file', bridge_params,
            '-p', ['use_sim_time:=', use_sim_time],
        ],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('nav2_bringup'),
            '/launch/bringup_launch.py',
        ]),
        launch_arguments={
            'map': map_file,
            # slam:=true builds the map online with slam_toolbox and skips
            # AMCL; slam_toolbox then owns map -> odom.
            'slam': slam_bool,
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            # hardware_launch already starts RViz; avoid a second window.
            'use_rviz': 'false',
        }.items(),
        condition=IfCondition(nav2),
    )

    # Frontier exploration. Needs slam:=true, because it drives to the edge of
    # the live map; with a static map there are no frontiers.
    explorer = Node(
        package='explore_lite',
        executable='explore',
        name='explore_node',
        output='screen',
        parameters=[explore_params, {'use_sim_time': use_sim_time}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        condition=IfCondition(explore),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value='/root/nav2_ws/urdf_modle/target_car.xacro',
            description='Absolute path to the robot Xacro file',
        ),
        DeclareLaunchArgument(
            'bridge_params',
            default_value='/root/nav2_ws/config/hardware_bridge.yaml',
            description='Parameters for the hardware bridge',
        ),
        DeclareLaunchArgument(
            'rvizconfig',
            # Hardware has odom -> base_footprint but no map frame, so RViz
            # must use odom as the fixed frame; the sim demo keeps map.
            default_value='/root/nav2_ws/launch/robot_preview_hardware.rviz',
            description='Absolute path to the RViz configuration',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz',
        ),
        DeclareLaunchArgument(
            'nav2',
            default_value='false',
            description='Start Nav2 as well (needs /scan and a map)',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='/root/nav2_ws/maps/map.yaml',
            description='Map for Nav2/AMCL (ignored when slam:=true)',
        ),
        DeclareLaunchArgument(
            'slam',
            default_value='false',
            description='Build the map online with slam_toolbox instead of loading a map',
        ),
        DeclareLaunchArgument(
            'explore',
            default_value='false',
            description='Run explore_lite frontier exploration (requires slam:=true)',
        ),
        DeclareLaunchArgument(
            'explore_params',
            default_value='/root/nav2_ws/config/explore_lite.yaml',
            description='Parameters for the explore_lite frontier explorer',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value='/root/nav2_ws/config/nav2_ackermann.yaml',
            description='Nav2 parameters tuned for the Ackermann car',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the Gazebo /clock (must stay false on hardware)',
        ),
        robot_state_publisher,
        bridge,
        rviz_node,
        nav2_bringup,
        explorer,
    ])
