#!/usr/bin/env python3
import os
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, String
from cv_bridge import CvBridge
from ultralytics import YOLO
import torch
from collections import deque

# ------------------- Трекер (исправленная версия) -------------------
class SignTracker:
    """
    Простой трекер на основе IOU с усреднением расстояний.
    """
    def __init__(self, max_age=10, min_hits=3, window_size=5):
        self.max_age = max_age
        self.min_hits = min_hits
        self.window_size = window_size
        self.tracks = []

    def update(self, detections):
        # Сопоставление детекций с существующими треками
        used = [False] * len(self.tracks)
        updated_tracks = []
        new_tracks = []

        for det in detections:
            det_type, cx, cy, w, h, dist = det
            best_iou = 0.3
            best_idx = -1
            for i, trk in enumerate(self.tracks):
                if used[i]:
                    continue
                if trk['type'] != det_type:
                    continue
                trk_cx, trk_cy, trk_w, trk_h = trk['last_box']
                iou = self._iou((cx, cy, w, h), (trk_cx, trk_cy, trk_w, trk_h))
                if iou > best_iou:
                    best_iou = iou
                    best_idx = i
            if best_idx >= 0:
                trk = self.tracks[best_idx]
                trk['age'] = 0
                trk['hits'] += 1
                trk['last_box'] = (cx, cy, w, h)
                trk['last_center'] = (cx, cy)
                trk['distances'].append(dist)
                used[best_idx] = True
                updated_tracks.append(trk)
            else:
                new_track = {
                    'type': det_type,
                    'age': 0,
                    'hits': 1,
                    'last_box': (cx, cy, w, h),
                    'last_center': (cx, cy),
                    'distances': deque([dist], maxlen=self.window_size),
                    'lost': 0,
                }
                new_tracks.append(new_track)

        # Обновляем возраст неиспользованных треков
        for i, trk in enumerate(self.tracks):
            if not used[i]:
                trk['age'] += 1
                trk['lost'] += 1
                updated_tracks.append(trk)

        # Добавляем новые треки
        updated_tracks.extend(new_tracks)

        # Удаляем старые
        self.tracks = [trk for trk in updated_tracks if trk['age'] < self.max_age]

        # Формируем выходные данные
        output = []
        for trk in self.tracks:
            if trk['hits'] >= self.min_hits:
                avg_dist = sum(trk['distances']) / len(trk['distances']) if trk['distances'] else 0.0
                output.append((trk['type'], avg_dist))
        return output

    def _iou(self, box1, box2):
        """box = (cx, cy, w, h)"""
        x1 = box1[0] - box1[2]/2
        y1 = box1[1] - box1[3]/2
        x2 = box1[0] + box1[2]/2
        y2 = box1[1] + box1[3]/2
        a1 = box2[0] - box2[2]/2
        b1 = box2[1] - box2[3]/2
        a2 = box2[0] + box2[2]/2
        b2 = box2[1] + box2[3]/2
        inter_x1 = max(x1, a1)
        inter_y1 = max(y1, b1)
        inter_x2 = min(x2, a2)
        inter_y2 = min(y2, b2)
        if inter_x2 <= inter_x1 or inter_y2 <= inter_y1:
            return 0.0
        inter_area = (inter_x2 - inter_x1) * (inter_y2 - inter_y1)
        area1 = box1[2] * box1[3]
        area2 = box2[2] * box2[3]
        return inter_area / (area1 + area2 - inter_area)

# ------------------- Главная нода -------------------
class SignDetectorNode(Node):
    def __init__(self):
        super().__init__('sign_detector_node')

        # --- Параметры ---
        self.declare_parameter('camera_params_file', 'camera_params.npz')
        self.declare_parameter('h_cam', 13.0)
        self.declare_parameter('h_target', 22.0)
        self.declare_parameter('pitch_deg', 0.0)
        self.declare_parameter('yaw_deg', 23.3)
        self.declare_parameter('max_distance', 300.0)
        self.declare_parameter('min_denom', 0.05)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('model_path', 'yolo_best_50epochs.pt')
        self.declare_parameter('conf_threshold', 0.25)

        params_file = self.get_parameter('camera_params_file').value
        self.h_cam = self.get_parameter('h_cam').value
        self.h_target = self.get_parameter('h_target').value
        self.delta_h = self.h_target - self.h_cam
        self.pitch_deg = self.get_parameter('pitch_deg').value
        self.yaw_deg = self.get_parameter('yaw_deg').value
        self.max_dist = self.get_parameter('max_distance').value
        self.min_denom = self.get_parameter('min_denom').value
        self.publish_debug = self.get_parameter('publish_debug').value
        model_path = self.get_parameter('model_path').value
        self.conf_threshold = self.get_parameter('conf_threshold').value

        # Загрузка калибровки
        if not os.path.exists(params_file):
            self.get_logger().error(f'Camera params file not found: {params_file}')
            raise FileNotFoundError(params_file)
        data = np.load(params_file)
        self.mtx = data['mtx']
        self.dist = data['dist']
        self.get_logger().info(f'Camera matrix loaded. cx={self.mtx[0,2]:.1f}, cy={self.mtx[1,2]:.1f}')

        # Проверка модели
        if not os.path.exists(model_path):
            self.get_logger().error(f'Model file not found: {model_path}')
            raise FileNotFoundError(model_path)

        # Определение устройства
        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.get_logger().info(f'Using device: {self.device}')
        if self.device == 'cuda':
            self.get_logger().info(f'GPU: {torch.cuda.get_device_name(0)}')
        else:
            self.get_logger().info('CUDA not available. Running on CPU.')

        # Загрузка модели
        self.model = YOLO(model_path)
        self.model.to(self.device)
        self.class_names = self.model.names
        self.get_logger().info(f'YOLO model loaded. Classes: {self.class_names}')

        # Трекер
        self.tracker = SignTracker(max_age=10, min_hits=3, window_size=5)

        self.bridge = CvBridge()

        # Публикаторы
        self.sign_type_pub = self.create_publisher(String, 'sign_type', 10)
        self.sign_dist_pub = self.create_publisher(Float64, 'sign_distance', 10)
        if self.publish_debug:
            self.debug_image_pub = self.create_publisher(Image, 'debug_image', 10)

        # Подписчик
        self.image_sub = self.create_subscription(
            Image,
            '/image_raw',
            self.image_callback,
            10
        )

        self.get_logger().info('Sign detector node ready with tracking.')

    def get_robot_coords(self, px, py):
        pts = np.array([[[px, py]]], dtype=np.float32)
        undistorted = cv2.undistortPoints(pts, self.mtx, self.dist, P=self.mtx)
        u, v = undistorted[0][0]

        fx, fy = self.mtx[0,0], self.mtx[1,1]
        cx, cy = self.mtx[0,2], self.mtx[1,2]

        x_c = (u - cx) / fx
        y_c = (v - cy) / fy

        p = np.radians(self.pitch_deg)
        denom = np.sin(p) - y_c * np.cos(p)
        if denom < self.min_denom:
            return None

        z_cam = self.delta_h * (np.cos(p) + y_c * np.sin(p)) / denom
        x_cam = (self.delta_h * x_c) / denom

        # Поворот в систему робота (yaw_deg не используется по замыслу пользователя)
        x_robot = x_cam
        z_robot = z_cam

        if z_robot > self.max_dist or z_robot < 0:
            return None
        return x_robot, z_robot

    def detect_signs(self, cv_image):
        results = self.model(cv_image, conf=self.conf_threshold, device=self.device)
        detections = []
        if results and len(results) > 0:
            boxes = results[0].boxes
            if boxes is not None:
                for box in boxes:
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                    class_id = int(box.cls[0].cpu().numpy())
                    label = self.class_names[class_id]
                    cx = (x1 + x2) / 2.0
                    cy = (y1 + y2) / 2.0
                    w = x2 - x1
                    h = y2 - y1
                    detections.append((label, cx, cy, w, h))
        return detections

    def draw_tracks(self, cv_image, tracks):
        img = cv_image.copy()
        for trk in tracks:
            if trk['hits'] < self.tracker.min_hits:
                continue
            cx, cy = trk['last_center']
            w, h = trk['last_box'][2], trk['last_box'][3]
            x1 = int(cx - w/2)
            y1 = int(cy - h/2)
            x2 = int(cx + w/2)
            y2 = int(cy + h/2)
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
            avg_dist = sum(trk['distances']) / len(trk['distances']) if trk['distances'] else 0.0
            label = f"{trk['type']} | {avg_dist:.1f} cm"
            cv2.putText(img, label, (x1, y1-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,0), 2)
        return img

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Image conversion error: {e}')
            return

        detections = self.detect_signs(cv_image)

        detections_with_dist = []
        for sign_type, cx, cy, w, h in detections:
            coords = self.get_robot_coords(cx, cy)
            if coords is None:
                self.get_logger().warn(f'Invalid coords for {sign_type} at ({cx:.1f},{cy:.1f})')
                continue
            x_robot, z_robot = coords
            detections_with_dist.append((sign_type, cx, cy, w, h, z_robot))
            self.get_logger().info(f'Detected {sign_type} at distance {z_robot:.1f} cm, offset {x_robot:.1f} cm')

        tracks_output = self.tracker.update(detections_with_dist)

        for sign_type, avg_dist in tracks_output:
            self.sign_type_pub.publish(String(data=sign_type))
            self.sign_dist_pub.publish(Float64(data=avg_dist))
            self.get_logger().info(f'Published track: {sign_type} distance {avg_dist:.1f} cm')

        if self.publish_debug:
            debug_img = self.draw_tracks(cv_image, self.tracker.tracks)
            debug_msg = self.bridge.cv2_to_imgmsg(debug_img, encoding='bgr8')
            self.debug_image_pub.publish(debug_msg)

def main(args=None):
    rclpy.init(args=args)
    node = SignDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
