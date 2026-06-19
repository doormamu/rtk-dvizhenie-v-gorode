#!/usr/bin/env python3
# arduino_bridge.py - исправленная заглушка, эмулирующая драйвер робота,
#                    теперь принимает целевые точки (Point) вместо строк.

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Quaternion, Twist
import threading

class ArduinoBridge(Node):
    def __init__(self):
        super().__init__('arduino_bridge')
        # Подписка на robot_cmd теперь типа Point
        self.sub_robot_cmd = self.create_subscription(Point, 'robot_cmd', self.robot_cmd_callback, 10)
        self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        self.pub_status = self.create_publisher(String, 'robot_cmd_status', 10)

        self.timer = None
        self.get_logger().info('ArduinoBridge (stub) started, waiting for robot_cmd (Point)...')

    def robot_cmd_callback(self, msg: Point):
        self.get_logger().info(f'Received robot_cmd (target point): x={msg.x}, y={msg.y}, angle={msg.z}')
        if self.timer:
            self.timer.cancel()
        self.timer = threading.Timer(0.5, self.send_done)
        self.timer.start()

    def send_done(self):
        # Отправляем статус DONE
        done_msg = String()
        done_msg.data = "DONE"
        self.pub_status.publish(done_msg)
        self.get_logger().info('Published robot_cmd_status: DONE')

        # Формируем корректное Odometry сообщение (нулевое)
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'

        odom_msg.pose.pose.position = Point(x=0.0, y=0.0, z=0.0)
        odom_msg.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        odom_msg.pose.covariance = [0.0] * 36

        twist = Twist()
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = 0.0
        odom_msg.twist.twist = twist
        odom_msg.twist.covariance = [0.0] * 36

        self.pub_odom.publish(odom_msg)
        self.get_logger().info('Published zero odometry')

def main(args=None):
    rclpy.init(args=args)
    node = ArduinoBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
