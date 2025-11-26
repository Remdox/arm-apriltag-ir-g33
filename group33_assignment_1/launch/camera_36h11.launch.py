from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import TextSubstitution
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    device_arg = DeclareLaunchArgument(
        'device',
        default_value=TextSubstitution(text='0'),
    )

    container = ComposableNodeContainer(
        name='apriltag_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='apriltag_ros',
                plugin='AprilTagNode',
                name='apriltag_detector',
                namespace='apriltag',
                remappings=[
                    ('/apriltag/image_rect', '/rgb_camera/image'),
                    ('/camera/camera_info', '/rgb_camera/camera_info')
                ],
                parameters=[
                    PathJoinSubstitution([
                        FindPackageShare('group33_assignment_1'),
                        'config',
                        'tags_36h11.yaml'
                    ]),
                    {'camera_frame': 'odom'},
                    {'publish_tf': True}
                ],
                extra_arguments=[{'use_intra_process_comms': True}]
            )
        ],
        output='screen'
    )

    return LaunchDescription([
        device_arg,
        container
    ])

