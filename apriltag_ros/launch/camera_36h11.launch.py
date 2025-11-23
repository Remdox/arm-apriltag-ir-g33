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
                package='camera_ros',
                plugin='camera::CameraNode',
                name='camera',
                namespace='camera',
                parameters=[{'camera': LaunchConfiguration('device')}],
                extra_arguments=[{'use_intra_process_comms': True}]
            ),
            
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='rectify',
                namespace='camera',
                remappings=[
                    ('image', '/camera/camera/image_raw'),
                    ('camera_info', '/camera/camera/camera_info')
                ],
                extra_arguments=[{'use_intra_process_comms': True}]
            ),
            
            ComposableNode(
                package='apriltag_ros',
                plugin='AprilTagNode',
                name='apriltag',
                namespace='apriltag',
                remappings=[
                    ('/apriltag/image_rect', '/camera/image_rect'),
                    ('/camera/camera_info', '/camera/camera/camera_info')
                ],
                parameters=[
                    PathJoinSubstitution([
                        FindPackageShare('apriltag_ros'),
                        'cfg',
                        'tags_36h11.yaml'
                    ])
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

