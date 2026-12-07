from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Paths
    demo_dir = os.path.dirname(os.path.realpath(__file__))
    sim_launch_path = os.path.join(demo_dir, 'simulation_launch.py')
    preview_launch_path = os.path.join(demo_dir, 'preview_launch.py')
    map_path = os.path.join(demo_dir, '../maps/map.yaml')

    # Arguments
    model_arg = DeclareLaunchArgument('model', default_value='/root/nav2_ws/urdf_modle/target_car.xacro')
    map_arg = DeclareLaunchArgument('map', default_value=map_path)
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value='/root/nav2_ws/config/nav2_ackermann.yaml',
        description='Nav2 parameters tuned for the Ackermann target car',
    )
    slam_arg = DeclareLaunchArgument(
        'slam',
        default_value='false',
        description='Build the map online with slam_toolbox instead of loading map.yaml',
    )
    explore_arg = DeclareLaunchArgument(
        'explore',
        default_value='false',
        description='Run explore_lite frontier exploration (requires slam:=true)',
    )
    explore_params_arg = DeclareLaunchArgument(
        'explore_params',
        default_value='/root/nav2_ws/config/explore_lite.yaml',
        description='Parameters for the explore_lite frontier explorer',
    )

    # nav2_bringup feeds `slam` into a Python expression, which needs Python
    # booleans.  Normalise so both `slam:=true` and `slam:=True` work.
    slam_bool = PythonExpression([
        "'", LaunchConfiguration('slam'), "'",
        ".strip().lower() in ('true', '1')",
    ])

    # 1. Launch Simulation
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch_path),
        launch_arguments={'model': LaunchConfiguration('model')}.items()
    )

    # 2. Launch RViz Preview. The mapping config uses map as the fixed frame
    # and adds the /plan path and /explore/frontiers markers.
    preview_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(preview_launch_path),
        launch_arguments={
            'model': LaunchConfiguration('model'),
            'gui': 'false',
            'rvizconfig': '/root/nav2_ws/launch/robot_preview_mapping.rviz',
            'use_sim_time': 'true',
        }.items()
    )

    # 3. Launch Nav2 Bringup
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('nav2_bringup'), '/launch/bringup_launch.py'
        ]),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'slam': slam_bool,
            'use_sim_time': 'true',
            'params_file': LaunchConfiguration('params_file'),
        }.items()
    )

    # 4. Optional frontier exploration, the same package the real car runs.
    explorer = Node(
        package='explore_lite',
        executable='explore',
        name='explore_node',
        output='screen',
        parameters=[LaunchConfiguration('explore_params'), {'use_sim_time': True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        condition=IfCondition(LaunchConfiguration('explore')),
    )

    return LaunchDescription([
        model_arg,
        map_arg,
        params_arg,
        slam_arg,
        explore_arg,
        explore_params_arg,
        sim_launch,
        preview_launch,
        nav2_bringup_launch,
        explorer,
    ])
