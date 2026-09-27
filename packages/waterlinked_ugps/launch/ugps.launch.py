from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ugps_ip_arg = DeclareLaunchArgument(
        'ugps_ip',
        default_value='192.168.194.94',
        description='Static IP of the Water Linked UGPS topside',
    )
    rate_hz_arg = DeclareLaunchArgument(
        'rate_hz',
        default_value='5.0',
        description='Poll rate for acoustic/global locator position (Hz)',
    )
    publish_raw_arg = DeclareLaunchArgument(
        'publish_raw',
        default_value='false',
        description='Also publish deprecated acoustic/raw position',
    )
    external_depth_arg = DeclareLaunchArgument(
        'external_depth_enable',
        default_value='false',
        description='Forward ROS depth to UGPS (needed for Locator-A1)',
    )
    external_depth_topic_arg = DeclareLaunchArgument(
        'external_depth_topic',
        default_value='/auv/depth',
        description='Float32 depth topic (meters, positive down)',
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution(
            [FindPackageShare('waterlinked_ugps'), 'config', 'ugps.yaml']
        ),
        description='YAML parameter file for ugps_node',
    )

    ugps_node = Node(
        package='waterlinked_ugps',
        executable='ugps_node',
        name='ugps_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'ugps_ip': LaunchConfiguration('ugps_ip'),
                'rate_hz': LaunchConfiguration('rate_hz'),
                'publish_raw': LaunchConfiguration('publish_raw'),
                'external_depth_enable': LaunchConfiguration('external_depth_enable'),
                'external_depth_topic': LaunchConfiguration('external_depth_topic'),
            },
        ],
    )

    return LaunchDescription(
        [
            ugps_ip_arg,
            rate_hz_arg,
            publish_raw_arg,
            external_depth_arg,
            external_depth_topic_arg,
            params_file_arg,
            ugps_node,
        ]
    )
