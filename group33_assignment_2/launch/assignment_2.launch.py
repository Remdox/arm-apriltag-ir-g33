from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    apriltag_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('group33_apriltag_ros'),
                'launch',
                'camera_36h11.launch.py'
            ])
        )
    )

    ir_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ir_launch'),
                'launch',
                'assignment_2.launch.py'
            ])
        )
    )

    #robot = Node(
    #    package='group33_assignment_2',
    #    executable='robot',
    #    name='robot'
    #)

    camera = Node(
        package='group33_assignment_2',
        executable='camera',
        name='camera'
    )

    return LaunchDescription([
        ir_launch,
        apriltag_launch,
        #robot,
        camera
    ])


