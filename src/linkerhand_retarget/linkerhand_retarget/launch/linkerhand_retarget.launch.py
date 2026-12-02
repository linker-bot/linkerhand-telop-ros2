from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'calibration',
            default_value='True',
            description='Enable Calibration'
        ),
        
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('left_control_topic', default_value='/cb_left_hand_control_cmd'),
        DeclareLaunchArgument('right_control_topic', default_value='/cb_right_hand_control_cmd'),
        Node(
            package='linkerhand_retarget',
            executable='handretarget',
            name='handretarget',
            namespace=LaunchConfiguration('namespace'),
            remappings=[
                ('/cb_left_hand_control_cmd', LaunchConfiguration('left_control_topic')),
                ('/cb_right_hand_control_cmd', LaunchConfiguration('right_control_topic')),
            ],
            output='screen',
            parameters=[{
                'calibration': LaunchConfiguration('calibration'),
            }]
        ),
    ])
