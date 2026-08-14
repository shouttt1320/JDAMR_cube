import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
def generate_launch_description():
    # 1. jdamr_base 모터/오도메트리 노드
    base_node = Node(
        package='jdamr_base',
        executable='jdamr_base_node',
        name='jdamr_base_node',
        output='screen'
    )
    # 2. static TF (base_footprint -> base_laser 라이다 위치 10cm 높이 설정)
    static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0.1', '0', '0', '0', 'base_footprint', 'base_laser'],
        output='screen'
    )
    # 3. LDROBOT D200 라이다 노드 포함
    lidar_pkg_dir = get_package_share_directory('ldlidar_stl_ros2')
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(lidar_pkg_dir, 'launch', 'ld19.launch.py')
        )
    )
    # 4. slam_toolbox 노드
    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'odom_frame': 'odom',
            'map_frame': 'map',
            'base_frame': 'base_footprint',
            'scan_topic': '/scan',
            'mode': 'mapping'
        }]
    )
    return LaunchDescription([
        base_node,
        static_tf_node,
        lidar_launch,
        slam_node
    ])