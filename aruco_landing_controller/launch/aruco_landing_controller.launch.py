from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('target_id', default_value='0',
                              description='ArUco marker ID to track'),
        DeclareLaunchArgument('kp_xy', default_value='0.35',
                              description='Proportional gain for XY velocity'),
        DeclareLaunchArgument('max_xy_speed', default_value='0.30',
                              description='Maximum XY velocity (m/s)'),
        DeclareLaunchArgument('descend_speed', default_value='0.20',
                              description='Vertical descent speed (m/s)'),
        DeclareLaunchArgument('align_threshold', default_value='0.15',
                              description='Horizontal error threshold for descent (m)'),
        DeclareLaunchArgument('land_height', default_value='0.30',
                              description='Landing height threshold (m)'),
        DeclareLaunchArgument('max_lock_time', default_value='20.0',
                              description='Max descent time after losing marker visibility (s)'),
        DeclareLaunchArgument('enable_descent', default_value='false',
                              description='Enable vertical descent'),
        DeclareLaunchArgument('sign_x', default_value='1.0',
                              description='Sign flip for X axis (direction tuning)'),
        DeclareLaunchArgument('sign_y', default_value='-1.0',
                              description='Sign flip for Y axis (direction tuning)'),
        DeclareLaunchArgument('local_position_topic', default_value='/fmu/out/vehicle_local_position',
                              description='PX4 vehicle local position topic'),
        DeclareLaunchArgument('require_valid_heading', default_value='true',
                              description='Require valid PX4 heading before controlling'),
        DeclareLaunchArgument('active_on_start', default_value='false',
                              description='Whether the controller is active on startup'),

        Node(
            package='aruco_landing_controller',
            executable='aruco_landing_controller',
            name='aruco_landing_controller',
            output='screen',
            parameters=[{
                'target_id': LaunchConfiguration('target_id'),
                'kp_xy': LaunchConfiguration('kp_xy'),
                'max_xy_speed': LaunchConfiguration('max_xy_speed'),
                'descend_speed': LaunchConfiguration('descend_speed'),
                'align_threshold': LaunchConfiguration('align_threshold'),
                'land_height': LaunchConfiguration('land_height'),
                'max_lock_time': LaunchConfiguration('max_lock_time'),
                'enable_descent': LaunchConfiguration('enable_descent'),
                'sign_x': LaunchConfiguration('sign_x'),
                'sign_y': LaunchConfiguration('sign_y'),
                'local_position_topic': LaunchConfiguration('local_position_topic'),
                'require_valid_heading': LaunchConfiguration('require_valid_heading'),
                'active_on_start': LaunchConfiguration('active_on_start'),
            }],
        ),
    ])
