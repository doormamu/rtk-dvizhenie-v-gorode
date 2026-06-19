# nav2.py (без изменений, но для полноты)
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Pose2D
from std_msgs.msg import String, Float64
import json
import math
from robot_emulator.map_config import FIELD_SIZE, CELL_SIZE, GRID_SIZE, OBSTACLE_CELLS, SIGN_POSITIONS

class Nav2(Node):
    def __init__(self):
        super().__init__('nav2')
        self.sub_encoder = self.create_subscription(String, 'encoder_data', self.encoder_callback, 10)
        self.sub_sign_pos = self.create_subscription(Float64, 'sign_position', self.sign_pos_callback, 10)
        self.sub_sign_type = self.create_subscription(String, 'sign_type', self.sign_type_callback, 10)
        self.sub_initial_pose = self.create_subscription(Pose2D, 'initial_pose', self.initial_pose_callback, 10)

        self.pub_position = self.create_publisher(Point, 'position', 10)
        self.pub_map = self.create_publisher(String, 'map', 10)

        self.initialized = False
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.signs = SIGN_POSITIONS.copy()
        self.get_logger().info(f'Loaded {len(self.signs)} sign positions')
        self.pending_sign = None

        self.get_logger().info('Nav2 started. Waiting for initial_pose...')

    def initial_pose_callback(self, msg):
        if self.initialized:
            self.get_logger().warn('Initial pose already set, ignoring new request')
            return

        self.x = msg.x
        self.y = msg.y
        self.theta = msg.theta
        self.initialized = True

        self.get_logger().info(f'Initial pose set: x={self.x:.1f} mm, y={self.y:.1f} mm, theta={self.theta:.3f} rad')
        self.publish_position()
        self.publish_map()

    def encoder_callback(self, msg):
        if not self.initialized:
            return
        try:
            data = json.loads(msg.data)
            dx_local = data.get('dx', 0.0)
            dy_local = data.get('dy', 0.0)
            dtheta = data.get('dtheta', 0.0)
        except json.JSONDecodeError:
            self.get_logger().warn('Invalid JSON in encoder_data')
            return

        dx_global = dx_local * math.cos(self.theta) - dy_local * math.sin(self.theta)
        dy_global = -dx_local * math.sin(self.theta) - dy_local * math.cos(self.theta)

        self.x += dx_global
        self.y += dy_global
        self.theta += dtheta
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        self.x = round(self.x)
        self.y = round(self.y)
        self.theta = round(self.theta, 6)

        self.publish_position()

    def sign_pos_callback(self, msg):
        self.pending_sign = msg.data
        self.get_logger().info(f'Received sign_position: {msg.data} mm')

    def sign_type_callback(self, msg):
        if self.pending_sign is None:
            self.get_logger().warn('Received sign_type without prior sign_position')
            return

        dist = self.pending_sign
        sign_type = msg.data
        self.get_logger().info(f'Received sign_type: {sign_type} at distance {dist} mm')

        sign_x_global = self.x + dist * math.cos(self.theta)
        sign_y_global = self.y - dist * math.sin(self.theta)
        self.get_logger().info(f'Calculated sign position: ({sign_x_global:.0f}, {sign_y_global:.0f})')

        found = False
        for i, (sx, sy, stype) in enumerate(self.signs):
            d = math.hypot(sx - sign_x_global, sy - sign_y_global)
            if d < 100:
                self.signs[i] = (sx, sy, sign_type)
                self.get_logger().info(f'Updated sign at ({sx},{sy}) to type {sign_type}')
                found = True
                break

        if not found:
            self.get_logger().warn(f'No sign found near ({sign_x_global:.0f},{sign_y_global:.0f})')

        self.pending_sign = None
        self.publish_map()

    def publish_position(self):
        pos_msg = Point()
        pos_msg.x = float(self.x)
        pos_msg.y = float(self.y)
        pos_msg.z = self.theta
        self.pub_position.publish(pos_msg)

    def publish_map(self):
        map_data = {
            'width': FIELD_SIZE,
            'height': FIELD_SIZE,
            'resolution': 1.0,
            'obstacles': OBSTACLE_CELLS,
            'signs': self.signs
        }
        msg = String()
        msg.data = json.dumps(map_data)
        self.pub_map.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = Nav2()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
