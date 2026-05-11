import os
import launch
import launch_ros.actions
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory 
from launch.actions import ExecuteProcess

def generate_launch_description():
    geo_move_velocity_node = Node(
            package='geo_insight',
            executable='move_velocity',
            name='move_velocity',
            output='screen')

    pkg_share = get_package_share_directory('geo_insight')
    depth_rviz_path = os.path.join(pkg_share, 'rviz/depth_cloud.rviz')
    image_lidar_rviz_path = os.path.join(pkg_share, 'rviz/image_lidar.rviz')

    geo_rviz_depth_node = launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='depth_rviz2',
            arguments=['-d', depth_rviz_path]
    )

    geo_rviz_image_lidar_node = launch_ros.actions.Node(
            package='rviz2',
            executable='rviz2',
            name='image_lidar_rviz2',
            arguments=['-d', image_lidar_rviz_path]
    )

    airsim_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('airsim_ros_pkgs'), 'launch/airsim_node.launch.py')
        )
    )

    geo_web_bridge_node = Node(
        package='geo_insight',
        executable='web_bridge',
        name='web_bridge',
        output='screen',
        parameters=[{
            'camera_topic': '/airsim_node/PX4/CameraImage/Scene',
            'lidar_topic': '/airsim_node/PX4/lidar/Lidar',
            'web_port': 8888,
        }]
    )

    # Create the launch description and populate
    ld = LaunchDescription()
    ld.add_action(airsim_node_launch)
    ld.add_action(geo_move_velocity_node)
    ld.add_action(geo_rviz_depth_node)
    ld.add_action(geo_rviz_image_lidar_node)
    ld.add_action(geo_web_bridge_node)
    return ld
