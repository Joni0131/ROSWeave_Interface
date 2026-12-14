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
    imu = LaunchConfiguration('imu')
    imu_info_topic = LaunchConfiguration('imu_info_topic')
    imu_mag_topic = LaunchConfiguration('imu_mag_topic')
    ekf_params = LaunchConfiguration('ekf_params')

    # nav2_bringup feeds `slam` into a Python expression, which needs Python
    # booleans.  Normalise so both `slam:=true` and `slam:=True` work.
    slam_bool = PythonExpression([
        "'", slam, "'", ".strip().lower() in ('true', '1')",
    ])

    # Same normalisation for the IMU fusion switch.
    imu_bool = PythonExpression([
        "'", imu, "'", ".strip().lower() in ('true', '1')",
    ])

    # With imu:=true the robot_localization EKF owns odom -> base_footprint
    # and publishes the fused pose on /odometry/filtered; Nav2 and the
    # velocity smoother must consume that instead of the bridge's raw /odom.
    # Normalize like slam_bool/imu_bool so `imu:=True` also works.
    nav2_odom_topic = PythonExpression([
        "'/odometry/filtered' if '", imu, "'.strip().lower() in ('true', '1') else 'odom'",
    ])

    # The real car tops out near 0.09 m/s.  Override the speed limit only for
    # the hardware launch; the shared sim config keeps its faster demo values.
    # CLOSED_LOOP makes the smoother verify the ACTUAL speed from odometry
    # instead of trusting the command stream.  NOTE: RewrittenYaml can only
    # rewrite scalar values (its convert() turns '0.09' into a float but
    # leaves '[0.09, 0.0, 1.1]' as a string, which the parameter server then
    # rejects against the double_array declaration), so the velocity limits
    # stay as YAML arrays; the controller's vx_max/vx_min rewrites above are
    # what actually cap the speed at 0.09 m/s.
    nav2_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'vx_max': '0.09',
            'vx_min': '-0.09',
            'controller_server.ros__parameters.odom_topic': nav2_odom_topic,
            'bt_navigator.ros__parameters.odom_topic': nav2_odom_topic,
            'velocity_smoother.ros__parameters.odom_topic': nav2_odom_topic,
            'velocity_smoother.ros__parameters.feedback': 'CLOSED_LOOP',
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
    # joint_state_publisher nor odom_tf_publisher is started here. With
    # imu:=true the EKF takes over the TF, so the bridge only keeps the /odom
    # topic (the EKF's input).
    bridge = ExecuteProcess(
        cmd=[
            'python3', '/root/nav2_ws/hardware_bridge.py',
            '--ros-args',
            '--params-file', bridge_params,
            '-p', ['use_sim_time:=', use_sim_time],
            '-p', ['publish_tf:=', PythonExpression([
                "'false' if '", imu, "'.strip().lower() in ('true', '1') else 'true'",
            ])],
        ],
        output='screen',
    )

    # IMU fusion (imu:=true): relay the firmware IMU topics to the standard
    # /imu/data and /imu/mag, then fuse them with the bridge odometry. The
    # EKF publishes /odometry/filtered and owns odom -> base_footprint; Nav2
    # reads the fused odometry through the rewrite above.
    imu_relay = ExecuteProcess(
        cmd=[
            'python3', '/root/nav2_ws/imu_relay.py',
            '--ros-args',
            '-p', ['imu_info_topic:=', imu_info_topic],
            '-p', ['mag_info_topic:=', imu_mag_topic],
            '-p', ['use_sim_time:=', use_sim_time],
        ],
        output='screen',
        condition=IfCondition(imu_bool),
    )

    imu_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter',
        output='screen',
        parameters=[ekf_params, {'use_sim_time': use_sim_time}],
        condition=IfCondition(imu_bool),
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
            default_value='/root/nav2_ws/urdf_model/target_car.xacro',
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
        DeclareLaunchArgument(
            'imu',
            default_value='false',
            description='Fuse the firmware IMU: relay its topics to /imu/data '
                        'and run a robot_localization EKF that takes over '
                        'odom -> base_footprint and Nav2 odometry',
        ),
        DeclareLaunchArgument(
            'imu_info_topic',
            default_value='/IMU_1_info',
            description='Firmware IMU topic: <component name>_info',
        ),
        DeclareLaunchArgument(
            'imu_mag_topic',
            default_value='/IMU_1_mag',
            description='Firmware magnetometer topic: <component name>_mag',
        ),
        DeclareLaunchArgument(
            'ekf_params',
            default_value='/root/nav2_ws/config/ekf.yaml',
            description='Parameters for the robot_localization EKF',
        ),
        robot_state_publisher,
        bridge,
        imu_relay,
        imu_ekf,
        rviz_node,
        nav2_bringup,
        explorer,
    ])
