#!/usr/bin/env python3
# transformer_node.py - преобразователь между data_vel и robot_cmd (теперь Point), encoder_data

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
import json
import math

class Transformer(Node):
    def __init__(self):
        super().__init__('transformer')
        self.sub_data_vel = self.create_subscription(String, 'data_vel', self.data_vel_callback, 10)
        self.sub_status = self.create_subscription(String, 'robot_cmd_status', self.status_callback, 10)
        self.sub_odom = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.sub_position = self.create_subscription(Point, '/position', self.position_callback, 10)

        # Издатель robot_cmd теперь отправляет Point
        self.pub_robot_cmd = self.create_publisher(Point, 'robot_cmd', 10)
        self.pub_encoder_data = self.create_publisher(String, 'encoder_data', 10)

        self.last_command = None          # храним последнюю команду для генерации encoder_data
        self.current_pose = (0.0, 0.0, 0.0)  # (x, y, angle) в мм и радианах

        self.get_logger().info('Transformer node started')

    def position_callback(self, msg: Point):
        """Обновляем текущее положение робота из навигационной системы."""
        self.current_pose = (msg.x, msg.y, msg.z)
        self.get_logger().debug(f'Position updated: x={msg.x}, y={msg.y}, angle={msg.z}')

    def data_vel_callback(self, msg: String):
        try:
            cmd = json.loads(msg.data)
            cmd_type = cmd.get('type')
            x, y, current_angle = self.current_pose

            if cmd_type == 'forward':
                distance = cmd.get('distance', 0.0)   # расстояние в мм
                # Вычисляем новое положение
                new_x = x + distance * math.cos(current_angle)
                new_y = y + distance * math.sin(current_angle)
                new_angle = current_angle
                # Сохраняем команду для encoder_data
                self.last_command = ('forward', distance)

                # Отправляем целевую точку
                target = Point()
                target.x = new_x
                target.y = new_y
                target.z = new_angle
                self.pub_robot_cmd.publish(target)
                self.get_logger().info(f'Converted data_vel -> robot_cmd (Point): x={new_x:.2f}, y={new_y:.2f}, angle={new_angle:.3f}')

            elif cmd_type == 'turn':
                angle_deg = cmd.get('angle', 0.0)   # угол в градусах
                angle_rad = math.radians(angle_deg)
                new_x = x
                new_y = y
                new_angle = current_angle + angle_rad
                self.last_command = ('turn', angle_rad)

                target = Point()
                target.x = new_x
                target.y = new_y
                target.z = new_angle
                self.pub_robot_cmd.publish(target)
                self.get_logger().info(f'Converted data_vel -> robot_cmd (Point): x={new_x:.2f}, y={new_y:.2f}, angle={new_angle:.3f}')

            else:
                self.get_logger().warn(f'Unknown command type: {cmd_type}')
                return

        except json.JSONDecodeError:
            self.get_logger().warn('Invalid JSON in data_vel')
        except Exception as e:
            self.get_logger().error(f'Error processing data_vel: {e}')

    def status_callback(self, msg: String):
        if msg.data == "DONE" and self.last_command is not None:
            cmd_type, value = self.last_command
            if cmd_type == 'forward':
                dx = value
                dy = 0.0
                dtheta = 0.0
            else:  # turn
                dx = 0.0
                dy = 0.0
                dtheta = value   # уже в радианах
            encoder_msg = json.dumps({
                'dx': dx,
                'dy': dy,
                'dtheta': dtheta
            })
            self.pub_encoder_data.publish(String(data=encoder_msg))
            self.get_logger().info(f'Published encoder_data: {encoder_msg}')
            self.last_command = None
        else:
            self.get_logger().debug(f'Received status: {msg.data}')

    def odom_callback(self, msg: Odometry):
        # Просто логируем для отладки (можно передать в GUI)
        self.get_logger().debug(f'Odom received: {msg.pose.pose.position.x}, {msg.pose.pose.position.y}')

def main(args=None):
    rclpy.init(args=args)
    node = Transformer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
