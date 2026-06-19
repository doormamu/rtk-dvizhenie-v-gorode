from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='robot_emulator', executable='sign_detection', name='sign_detection'),
        Node(package='robot_emulator', executable='nav2', name='nav2'),
        Node(package='robot_emulator', executable='motion_manager', name='motion_manager'),
        Node (package='robot_emulator', executable='arduino_bridge', name='arduino_bridge'), # заменена на оригинал - отключить
        Node(package='robot_emulator', executable='transformer_node', name='transformer_node'),
        Node(package='robot_emulator', executable='emulator', name='emulator'),
    ])
