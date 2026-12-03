from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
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

    # 1. Launch Simulation
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch_path),
        launch_arguments={'model': LaunchConfiguration('model')}.items()
    )

    # 2. Launch RViz Preview
    preview_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(preview_launch_path),
        launch_arguments={
            'model': LaunchConfiguration('model'),
            'gui': 'false',
            'rvizconfig': '/root/nav2_ws/launch/robot_preview.rviz',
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
            'use_sim_time': 'true',
            'params_file': LaunchConfiguration('params_file'),
        }.items()
    )

    return LaunchDescription([
        model_arg,
        map_arg,
        params_arg,
        sim_launch,
        preview_launch,
        nav2_bringup_launch
    ])
