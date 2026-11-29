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
    map_path = os.path.join(demo_dir, '../maps/map.yaml')
    
    # Arguments
    model_arg = DeclareLaunchArgument('model', default_value='/root/nav2_ws/urdf_modle/simple_car.xacro')
    map_arg = DeclareLaunchArgument('map', default_value=map_path)

    # 1. Launch Simulation
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch_path),
        launch_arguments={'model': LaunchConfiguration('model')}.items()
    )

    # 2. Launch Nav2 Bringup
    nav2_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            get_package_share_directory('nav2_bringup'), '/launch/bringup_launch.py'
        ]),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': 'true'
        }.items()
    )

    return LaunchDescription([
        model_arg,
        map_arg,
        sim_launch,
        nav2_bringup_launch
    ])
