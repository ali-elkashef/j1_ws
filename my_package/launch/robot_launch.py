import os
import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory



def generate_launch_description():
    package_dir = get_package_share_directory('my_package')

    static_tf_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_camera',
        arguments=['-0.027', '0', '0.5', '0', '0', '0', 'base_link', 'oak_right_camera_optical_frame']
    )
    static_tf_map = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']
    )


    static_tf_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_laser',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'laser']
    )
    static_tf_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_base_link',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'base_link']
    )


    lidar_costmap = Node(
        package='my_package',
        executable='lidar_costmap_node',
        name='lidar_costmap_node',
        output='screen',
    )

    camera_costmap = Node(
        package='my_package',
        executable='camera_costmap_node',
        name='camera_costmap_node',
        output='screen',
    )

    merger = Node(
        package='my_package',
        executable='merger_node',
        name='merger_node',
        output='screen',
    )
    local_costmap = Node(
        package='nav2_costmap_2d',
        executable='nav2_costmap_2d',
        name='local_costmap',
        parameters=[os.path.join(package_dir, 'config', 'nav2_costmap.yaml')]
    )

    return LaunchDescription([
        
        static_tf_map,
        static_tf_base_link,
        static_tf_laser,
        static_tf_camera,
        lidar_costmap,
        camera_costmap,
        merger,
        local_costmap
        
        
    ])