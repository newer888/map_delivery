import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():

    declare_launch = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(get_package_share_directory('map_delivery'), 'config', 'map_delivery_params.yaml'),
        description='Path to the map delivery parameters file'
    )
    
    map_delivery_param_path = LaunchConfiguration('params_file')

    return LaunchDescription([
        declare_launch,
        Node(
            package='map_delivery',
            executable='map_delivery_node',
            name='map_delivery_node',
            parameters=[map_delivery_param_path],
            output='screen'
        )
    ])