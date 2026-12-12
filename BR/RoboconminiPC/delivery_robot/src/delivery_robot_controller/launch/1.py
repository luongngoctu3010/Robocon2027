from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    # 1. Node Lidar (SLLidar)
    sllidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        parameters=[{
            'serial_port': '/dev/lidar_port',
            'serial_baudrate': 115200,
            'frame_id': 'laser_frame',
            'angle_compensate': True,
            'scan_mode': 'Standard'
        }],
        output='screen'
    )

    # 2. Node điều khiển Hoverboard qua UDP Ethernet
    # Mini PC Ethernet: 192.168.10.2
    # STM32F767:       192.168.10.1
    # UDP command port: 5005
    hoverboard_node = Node(
        package='delivery_robot_controller',
        executable='hoverboard_node',
        name='hoverboard_node',
        parameters=[{
            'stm32_ip': '192.168.10.1',
            'stm32_port': 5005
        }],
        output='screen'
    )

    # 3. Node điều khiển bằng bàn phím
    teleop_keyboard_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_keyboard_node',
        output='screen',
        prefix='xterm -e'
    )

    return LaunchDescription([
        # Bỏ comment dòng dưới nếu muốn chạy Lidar
        # sllidar_node,

        hoverboard_node,
        teleop_keyboard_node
    ])
