#!/usr/bin/env python3
# motion_manager.py – исправленная версия с синхронизацией по статусу драйвера
# и корректным вызовом handle_arrived_at_cross после завершения всей последовательности (движение+поворот)

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Point
import json
import math
import threading
from typing import List, Tuple, Optional, Set
import networkx as nx

from robot_emulator.map_config import (
    VERTICAL_LINES, HORIZONTAL_LINES, find_nearest_line,
    CELL_SIZE, get_cell_info, get_start_orientation,
    get_stopping_points, SIGN_POSITIONS
)

LOOK_AHEAD_DIST = 1600
MAX_SIGN_DIST = 400
ANGLE_THRESHOLD = 0.05


class MotionManager(Node):
    def __init__(self):
        super().__init__('motion_manager')
        self.sub_map = self.create_subscription(String, 'map', self.map_callback, 10)
        self.sub_position = self.create_subscription(Point, 'position', self.position_callback, 10)
        self.sub_start_motion = self.create_subscription(String, 'start_motion', self.start_motion_callback, 10)
        self.sub_cmd_status = self.create_subscription(String, 'robot_cmd_status', self.cmd_status_callback, 10)

        self.pub_vel = self.create_publisher(String, 'data_vel', 10)
        self.pub_motion_state = self.create_publisher(String, 'position_motion_manager', 10)

        self.current_v_idx = None
        self.current_h_idx = None
        self.current_x = None
        self.current_y = None
        self.current_theta = None

        self.command_queue = []
        self.current_command = None
        self.waiting_for_cmd_done = False

        self.auto_mode = False
        self.waiting_for_scan = False
        self.waiting_pause = False
        self.scan_timer = None
        self.pause_timer = None

        self.cycle_phase = None
        self.first_stop_point = None
        self.second_stop_point = None

        self.map_signs = []

        self.first_stop_sign_type = "empty"
        self.second_stop_sign_type = "empty"

        self.all_sign_points = [(x, y) for (x, y, _) in SIGN_POSITIONS]
        self.visited_signs = [False] * len(self.all_sign_points)

        self.graph = nx.MultiDiGraph()
        for v_idx in range(len(VERTICAL_LINES)):
            for h_idx in range(len(HORIZONTAL_LINES)):
                self.graph.add_node((v_idx, h_idx))
        self.get_logger().info(f'Initialized graph with {len(self.graph.nodes)} vertices')

        self.current_route = []
        self.target_cross_vertex = None

        # Флаг для отложенного вызова handle_arrived_at_cross после полного выполнения команды на перекрёсток
        self.pending_cross_arrival = False

        self.get_logger().info('MotionManager node started, waiting for first position...')

    # ------------------- Подписки и базовые методы -------------------
    def position_callback(self, msg):
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_theta = msg.z

        cell_x, cell_y, cell_type = get_cell_info(self.current_x, self.current_y)
        v_idx, _ = find_nearest_line(self.current_x, VERTICAL_LINES)
        h_idx, _ = find_nearest_line(self.current_y, HORIZONTAL_LINES)

        if self.current_v_idx is None:
            self.current_v_idx = v_idx
            self.current_h_idx = h_idx
            self.get_logger().info(f'Auto-initialized lines: v{self.current_v_idx}, h{self.current_h_idx}')
        else:
            if v_idx != self.current_v_idx:
                self.get_logger().info(f'Switched vertical line: v{self.current_v_idx} -> v{v_idx}')
                self.current_v_idx = v_idx
            if h_idx != self.current_h_idx:
                self.get_logger().info(f'Switched horizontal line: h{self.current_h_idx} -> h{h_idx}')
                self.current_h_idx = h_idx

        state_msg = {
            'x': self.current_x, 'y': self.current_y, 'theta': self.current_theta,
            'v_idx': self.current_v_idx, 'h_idx': self.current_h_idx,
            'cell_x': cell_x, 'cell_y': cell_y, 'cell_type': cell_type
        }
        self.pub_motion_state.publish(String(data=json.dumps(state_msg)))

        if not self.waiting_for_cmd_done:
            self.process_queue()

    def map_callback(self, msg):
        try:
            data = json.loads(msg.data)
            self.map_signs = data.get('signs', [])
            self.get_logger().debug(f'Map updated, {len(self.map_signs)} signs loaded')
        except Exception as e:
            self.get_logger().error(f'Failed to parse map: {e}')

    def cmd_status_callback(self, msg):
        if msg.data == "DONE":
            self.waiting_for_cmd_done = False
            self.get_logger().debug('Received DONE from driver')
            self.process_queue()
        else:
            self.get_logger().debug(f'Received status: {msg.data}')

    def start_motion_callback(self, msg):
        if self.current_v_idx is None:
            self.get_logger().warn('No position received yet, ignoring start motion')
            return
        if self.command_queue or self.current_command:
            self.get_logger().warn('Motion already in progress, ignoring')
            return

        self.get_logger().info('Starting motion sequence...')
        cell_x, cell_y, _ = get_cell_info(self.current_x, self.current_y)
        x_min = cell_x * CELL_SIZE
        x_max = (cell_x + 1) * CELL_SIZE
        y_min = cell_y * CELL_SIZE
        y_max = (cell_y + 1) * CELL_SIZE

        candidates = []
        for v in VERTICAL_LINES:
            if x_min <= v <= x_max:
                for h in HORIZONTAL_LINES:
                    if y_min <= h <= y_max:
                        candidates.append((v, h))

        center = (2000.0, 2000.0)
        best_point = min(candidates, key=lambda p: math.hypot(p[0]-center[0], p[1]-center[1]))

        dx = best_point[0] - self.current_x
        dy = best_point[1] - self.current_y
        target_angle = -math.atan2(dy, dx)
        delta_angle = target_angle - self.current_theta
        delta_angle = math.atan2(math.sin(delta_angle), math.cos(delta_angle))
        distance = math.hypot(dx, dy)

        start_orientation_deg = get_start_orientation(cell_x, cell_y)
        start_orientation = math.radians(start_orientation_deg)
        final_delta = start_orientation - target_angle
        final_delta = math.atan2(math.sin(final_delta), math.cos(final_delta))

        self.get_logger().info(f'Target point: {best_point}')
        self.get_logger().info(f'Delta angle: {math.degrees(delta_angle):.1f}°, distance: {distance:.1f} mm')
        self.get_logger().info(f'Final orientation: {start_orientation_deg}°')
        self.get_logger().info(f'Final delta: {math.degrees(final_delta):.1f}°')

        self.command_queue = [
            {'type': 'turn', 'angle': math.degrees(delta_angle), 'target_angle': target_angle},
            {'type': 'forward', 'distance': distance, 'target_point': best_point},
            {'type': 'turn', 'angle': math.degrees(final_delta), 'target_angle': start_orientation}
        ]

        self.send_next_command()

    def send_next_command(self):
        if not self.command_queue:
            self.current_command = None
            # Если был отложен вызов handle_arrived_at_cross, вызываем его сейчас
            if self.pending_cross_arrival:
                self.pending_cross_arrival = False
                self.handle_arrived_at_cross()
            # Если автономный режим ещё не включен, включаем его сразу после выравнивания
            if not self.auto_mode:
                self.get_logger().info('Alignment completed, enabling auto mode')
                self.start_auto_mode()
            elif self.auto_mode and not self.waiting_for_scan and not self.waiting_pause:
                if self.cycle_phase == 'action':
                    self.get_logger().info('Action completed, starting new cycle.')
                    self.cycle_phase = None
                    self.first_stop_point = None
                    self.second_stop_point = None
                    self.first_stop_sign_type = "empty"
                    self.second_stop_sign_type = "empty"
                    self.pause_then_do(1.0, self.start_cycle)
                elif self.cycle_phase is None:
                    self.pause_then_do(1.0, self.start_cycle)
            return

        self.current_command = self.command_queue.pop(0)
        cmd_data = {'type': self.current_command['type']}
        if self.current_command['type'] == 'turn':
            cmd_data['angle'] = self.current_command['angle']
        elif self.current_command['type'] == 'forward':
            cmd_data['distance'] = self.current_command['distance']
        else:
            self.get_logger().error(f'Unknown command type: {self.current_command["type"]}')
            self.current_command = None
            return

        self.waiting_for_cmd_done = True
        self.pub_vel.publish(String(data=json.dumps(cmd_data)))
        self.get_logger().info(f'Sent command: {cmd_data}')

    def process_queue(self):
        if not self.current_command:
            if self.command_queue:
                self.send_next_command()
            else:
                # Если нет текущей команды и очередь пуста, а автономный режим ещё не включён, включаем
                if not self.auto_mode and self.current_v_idx is not None:
                    self.start_auto_mode()
            return

        if self.waiting_for_cmd_done:
            return

        cmd = self.current_command
        if cmd['type'] == 'turn':
            target_angle = cmd['target_angle']
            diff = abs(self.current_theta - target_angle)
            diff = min(diff, 2*math.pi - diff)
            if diff < 0.05:
                self.get_logger().info('Turn command completed')
                self._on_command_complete()
        elif cmd['type'] == 'forward':
            target_point = cmd['target_point']
            dist = math.hypot(self.current_x - target_point[0], self.current_y - target_point[1])
            if dist < 10.0:
                self.get_logger().info('Move command completed')
                self._on_command_complete()
                # Если это была стоп-точка, обрабатываем сразу (после стоп-точки нет поворота)
                if hasattr(self, 'target_stop_point') and target_point == self.target_stop_point:
                    self.handle_arrived_at_stop()
                # Для перекрёстка не вызываем сразу, а ставим флаг – вызов будет после завершения всех команд
                elif hasattr(self, 'target_cross_point') and target_point == self.target_cross_point:
                    self.pending_cross_arrival = True

    def _on_command_complete(self):
        self.current_command = None
        # Увеличенная задержка для стабилизации (особенно для поворотов)
        self.pause_then_do(0.5, self.send_next_command)

    def pause_then_do(self, delay, callback):
        if self.pause_timer:
            self.pause_timer.cancel()
        self.waiting_pause = True
        self.pause_timer = threading.Timer(delay, lambda: self._do_after_pause(callback))
        self.pause_timer.start()

    def _do_after_pause(self, callback):
        self.waiting_pause = False
        callback()

    # ------------------- Детекция знака -------------------
    def detect_sign_at_stop(self) -> Tuple[str, Optional[Tuple[float, float]]]:
        if not self.map_signs:
            self.get_logger().debug('No map signs available')
            return "empty", None

        dir_x = math.cos(self.current_theta)
        dir_y = -math.sin(self.current_theta)

        candidates = []
        for (sx, sy, stype) in self.map_signs:
            dx = sx - self.current_x
            dy = sy - self.current_y
            dist = math.hypot(dx, dy)
            if dist > MAX_SIGN_DIST:
                continue
            dot = (dx * dir_x + dy * dir_y) / dist
            if dot > ANGLE_THRESHOLD:
                candidates.append((dist, stype, (sx, sy)))

        if not candidates:
            self.get_logger().info('No sign detected')
            return "empty", None

        candidates.sort(key=lambda x: x[0])
        best_dist, best_sign, best_coords = candidates[0]
        self.get_logger().info(f'Detected sign "{best_sign}" at distance {best_dist:.0f} mm')
        return best_sign, best_coords

    # ------------------- Обработка прибытия в стоп-точку -------------------
    def handle_arrived_at_stop(self):
        self.get_logger().info('Arrived at stop point, detecting sign...')

        sign_type, sign_coords = self.detect_sign_at_stop()

        if sign_coords is not None:
            idx = self._find_sign_index(sign_coords[0], sign_coords[1])
            if idx is not None and not self.visited_signs[idx]:
                self.visited_signs[idx] = True
                self.get_logger().info(f'Marked sign at ({sign_coords[0]:.0f},{sign_coords[1]:.0f}) as visited')
            elif idx is not None and self.visited_signs[idx]:
                self.get_logger().info(f'Sign at ({sign_coords[0]:.0f},{sign_coords[1]:.0f}) already visited')

        if self.cycle_phase == 'first_stop':
            self.first_stop_sign_type = sign_type
            self.get_logger().info(f'First stop sign: {sign_type}')
        elif self.cycle_phase == 'second_stop':
            self.second_stop_sign_type = sign_type
            self.get_logger().info(f'Second stop sign: {sign_type}')

        if sign_type == "Bus_Station":
            self.get_logger().info('Bus station: stopping for 5 seconds')
            self._stop_and_wait(5.0)
        elif sign_type == "Parking":
            self.get_logger().info('Parking: stopping for 10 seconds')
            self._stop_and_wait(10.0)
        else:
            self._stop_and_wait(1.0)

    def _find_sign_index(self, x, y, tol=10.0) -> Optional[int]:
        for i, (sx, sy) in enumerate(self.all_sign_points):
            if math.hypot(sx - x, sy - y) < tol:
                return i
        return None

    def _stop_and_wait(self, duration):
        if self.scan_timer:
            self.scan_timer.cancel()
        self.waiting_for_scan = True
        self.scan_timer = threading.Timer(duration, self.finish_scan)
        self.scan_timer.start()

    def finish_scan(self):
        self.waiting_for_scan = False
        self.scan_timer = None
        self.get_logger().info('Scan finished.')

        if self.cycle_phase == 'first_stop':
            self.get_logger().info('Moving to second stop point.')
            self.cycle_phase = 'second_stop'
            self.pause_then_do(0.5, lambda: self.find_and_move_to_stop_point(first=False))
        elif self.cycle_phase == 'second_stop':
            self.get_logger().info('Making decision based on detected signs.')
            self.pause_then_do(1.0, self.decide_next_action)

    # ------------------- Циклическая логика -------------------
    def start_auto_mode(self):
        if not self.auto_mode:
            self.auto_mode = True
            self.get_logger().info('Auto mode enabled. Waiting before first cycle...')
            self.pause_then_do(1.0, self.start_cycle)

    def start_cycle(self):
        if not self.auto_mode or self.waiting_for_scan or self.waiting_pause:
            return
        if self.current_command or self.command_queue:
            return

        self.get_logger().info('=== CYCLE START ===')
        self.cycle_phase = 'first_stop'
        self.find_and_move_to_stop_point(first=True)

    def find_and_move_to_stop_point(self, first):
        all_stop_points = get_stopping_points()
        if not all_stop_points:
            self.get_logger().warn('No stop points defined')
            return

        dir_x = math.cos(self.current_theta)
        dir_y = -math.sin(self.current_theta)

        candidates = []
        for (px, py) in all_stop_points:
            dx = px - self.current_x
            dy = py - self.current_y
            dist = math.hypot(dx, dy)
            if dist < 1e-6 or dist > LOOK_AHEAD_DIST:
                continue
            vx = dx / dist
            vy = dy / dist
            dot = dir_x*vx + dir_y*vy
            if dot > 0.8:
                if not first and self.first_stop_point:
                    dist_to_first = math.hypot(self.first_stop_point[0] - self.current_x,
                                               self.first_stop_point[1] - self.current_y)
                    if dist <= dist_to_first + 50:
                        continue
                candidates.append((px, py, dist, dot))

        if not candidates:
            self.get_logger().warn(f'No suitable stop point found for {"first" if first else "second"} stop')
            self.get_logger().info('No stop points on this intersection. Stopping auto mode.')
            self.auto_mode = False
            return

        candidates.sort(key=lambda p: p[2])
        best = candidates[0]
        target = (best[0], best[1])
        if first:
            self.first_stop_point = target
            self.get_logger().info(f'First stop point: {target}, distance {best[2]:.1f} mm')
        else:
            self.second_stop_point = target
            self.get_logger().info(f'Second stop point: {target}, distance {best[2]:.1f} mm')

        self._go_to_point(target[0], target[1], is_stop=True)

    # ------------------- Вспомогательные методы движения -------------------
    def _go_to_point(self, x, y, is_stop=False):
        dx = x - self.current_x
        dy = y - self.current_y
        target_angle = -math.atan2(dy, dx)
        delta_angle = target_angle - self.current_theta
        delta_angle = math.atan2(math.sin(delta_angle), math.cos(delta_angle))
        distance = math.hypot(dx, dy)

        commands = []
        if abs(delta_angle) > 0.05:
            commands.append({'type': 'turn', 'angle': math.degrees(delta_angle), 'target_angle': target_angle})
        commands.append({'type': 'forward', 'distance': distance, 'target_point': (x, y)})

        self.command_queue = commands
        self.target_stop_point = (x, y) if is_stop else None
        self.send_next_command()

    def _build_and_send_move_commands(self, target_x, target_y, turn_angle_deg=None):
        dx = target_x - self.current_x
        dy = target_y - self.current_y
        target_angle = -math.atan2(dy, dx)
        delta_angle = target_angle - self.current_theta
        delta_angle = math.atan2(math.sin(delta_angle), math.cos(delta_angle))
        distance = math.hypot(dx, dy)

        commands = []
        if abs(delta_angle) > 0.05:
            commands.append({'type': 'turn', 'angle': math.degrees(delta_angle), 'target_angle': target_angle})
        commands.append({'type': 'forward', 'distance': distance, 'target_point': (target_x, target_y)})

        if turn_angle_deg is not None:
            new_angle = target_angle + math.radians(turn_angle_deg)
            new_angle = math.atan2(math.sin(new_angle), math.cos(new_angle))
            commands.append({'type': 'turn', 'angle': turn_angle_deg, 'target_angle': new_angle})

        self.command_queue = commands
        self.target_cross_point = (target_x, target_y)
        # Устанавливаем флаг, что мы ожидаем прибытия на перекрёсток после всех команд
        self.pending_cross_arrival = True
        self.send_next_command()

    def _get_intersection_candidates(self):
        dir_x = math.cos(self.current_theta)
        dir_y = -math.sin(self.current_theta)
        _, v_line = find_nearest_line(self.current_x, VERTICAL_LINES)
        _, h_line = find_nearest_line(self.current_y, HORIZONTAL_LINES)

        is_horizontal = abs(dir_x) > 0.7
        is_vertical = abs(dir_y) > 0.7

        candidates = []
        if is_horizontal:
            for v in VERTICAL_LINES:
                if (dir_x > 0 and v > self.current_x) or (dir_x < 0 and v < self.current_x):
                    dist = abs(v - self.current_x)
                    if dist <= LOOK_AHEAD_DIST:
                        candidates.append((v, h_line, dist))
        elif is_vertical:
            for h in HORIZONTAL_LINES:
                if (dir_y > 0 and h > self.current_y) or (dir_y < 0 and h < self.current_y):
                    dist = abs(h - self.current_y)
                    if dist <= LOOK_AHEAD_DIST:
                        candidates.append((v_line, h, dist))
        return candidates

    # ---------- Функции поворотов ----------
    def _go_right_turn(self):
        candidates = self._get_intersection_candidates()
        if not candidates:
            self.get_logger().error('No intersection points ahead for right turn')
            self.auto_mode = False
            return
        candidates.sort(key=lambda p: p[2])
        nearest = candidates[0]
        target_x, target_y = nearest[0], nearest[1]
        self._build_and_send_move_commands(target_x, target_y, turn_angle_deg=90.0)

    def _go_left_turn(self):
        candidates = self._get_intersection_candidates()
        if not candidates:
            self.get_logger().error('No intersection points ahead for left turn')
            self.auto_mode = False
            return
        candidates.sort(key=lambda p: p[2])
        farthest = candidates[-1]
        far_x, far_y = farthest[0], farthest[1]

        nearest = candidates[0]
        left_target = self._get_opposite_point_in_cell(nearest[0], nearest[1])
        if left_target is None:
            self.get_logger().error('Cannot compute opposite point for left turn')
            self.auto_mode = False
            return

        dx = far_x - self.current_x
        dy = far_y - self.current_y
        target_angle1 = -math.atan2(dy, dx)
        delta_angle1 = target_angle1 - self.current_theta
        delta_angle1 = math.atan2(math.sin(delta_angle1), math.cos(delta_angle1))
        dist1 = math.hypot(dx, dy)

        commands = []
        if abs(delta_angle1) > 0.05:
            commands.append({'type': 'turn', 'angle': math.degrees(delta_angle1), 'target_angle': target_angle1})
        commands.append({'type': 'forward', 'distance': dist1, 'target_point': (far_x, far_y)})

        commands.append({'type': 'turn', 'angle': -90.0, 'target_angle': target_angle1 - math.radians(90.0)})

        final_angle = target_angle1 - math.radians(90.0)
        dx2 = left_target[0] - far_x
        dy2 = left_target[1] - far_y
        target_angle2 = -math.atan2(dy2, dx2)
        delta_angle2 = target_angle2 - final_angle
        delta_angle2 = math.atan2(math.sin(delta_angle2), math.cos(delta_angle2))
        dist2 = math.hypot(dx2, dy2)
        if abs(delta_angle2) > 0.05:
            commands.append({'type': 'turn', 'angle': math.degrees(delta_angle2), 'target_angle': target_angle2})
        commands.append({'type': 'forward', 'distance': dist2, 'target_point': left_target})

        self.command_queue = commands
        self.target_cross_point = left_target
        self.pending_cross_arrival = True
        self.send_next_command()

    def _get_opposite_point_in_cell(self, x, y) -> Optional[Tuple[float, float]]:
        cell_x, cell_y, _ = get_cell_info(x, y)
        v_left_idx = cell_x
        v_right_idx = cell_x + 1
        h_bottom_idx = cell_y
        h_top_idx = cell_y + 1
        vertices = [
            (v_left_idx, h_bottom_idx),
            (v_left_idx, h_top_idx),
            (v_right_idx, h_bottom_idx),
            (v_right_idx, h_top_idx)
        ]
        input_vertex = self._coords_to_vertex(x, y)
        if input_vertex is None:
            self.get_logger().error(f'Cannot find vertex for point ({x},{y})')
            return None
        for v in vertices:
            if v != input_vertex and v[0] != input_vertex[0] and v[1] != input_vertex[1]:
                opposite = v
                break
        else:
            self.get_logger().error('No opposite vertex found in cell')
            return None
        return (VERTICAL_LINES[opposite[0]], HORIZONTAL_LINES[opposite[1]])

    # ------------------- Построение графа -------------------
    def _get_current_vertex(self) -> Tuple[int, int]:
        return (self.current_v_idx, self.current_h_idx)

    def _coords_to_vertex(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        v_idx = min(range(len(VERTICAL_LINES)), key=lambda i: abs(VERTICAL_LINES[i] - x))
        h_idx = min(range(len(HORIZONTAL_LINES)), key=lambda i: abs(HORIZONTAL_LINES[i] - y))
        if abs(VERTICAL_LINES[v_idx] - x) > 10 or abs(HORIZONTAL_LINES[h_idx] - y) > 10:
            self.get_logger().warn(f'Point ({x},{y}) does not lie on a rail line')
            return None
        return (v_idx, h_idx)

    def _add_edges_from_candidates(self, allowed: Set[str]):
        candidates = self._get_intersection_candidates()
        if not candidates:
            self.get_logger().debug('No intersection candidates, cannot add edges')
            return

        candidates.sort(key=lambda p: p[2])
        nearest = candidates[0]
        farthest = candidates[-1]

        current = self._get_current_vertex()
        added = False

        if 'right' in allowed:
            neighbor = self._coords_to_vertex(nearest[0], nearest[1])
            if neighbor and neighbor != current:
                self.graph.add_edge(current, neighbor, action='right')
                self.get_logger().info(f'Added edge {current} -> {neighbor} : right (point {nearest[0]},{nearest[1]})')
                added = True

        if 'straight' in allowed:
            neighbor = self._coords_to_vertex(farthest[0], farthest[1])
            if neighbor and neighbor != current:
                self.graph.add_edge(current, neighbor, action='straight')
                self.get_logger().info(f'Added edge {current} -> {neighbor} : straight (point {farthest[0]},{farthest[1]})')
                added = True

        if 'left' in allowed:
            left_target = self._get_opposite_point_in_cell(nearest[0], nearest[1])
            if left_target is not None:
                neighbor = self._coords_to_vertex(left_target[0], left_target[1])
                if neighbor and neighbor != current:
                    self.graph.add_edge(current, neighbor, action='left')
                    self.get_logger().info(f'Added edge {current} -> {neighbor} : left (point {left_target[0]},{left_target[1]})')
                    added = True
            else:
                self.get_logger().warn('Could not compute opposite point for left edge')

        if not added:
            self.get_logger().warn('No edges added from current vertex')

    def _get_allowed_directions(self, sign_type: str) -> Set[str]:
        if sign_type == "Forward_Only":
            return {'straight'}
        elif sign_type == "Left_Only":
            return {'left'}
        elif sign_type == "Right_Only":
            return {'right'}
        elif sign_type == "No_Left":
            return {'straight', 'right'}
        elif sign_type == "No_Right":
            return {'straight', 'left'}
        else:
            return {'straight', 'right', 'left'}

    # ------------------- Поиск целевой вершины для знака -------------------
    def _get_target_cross_for_sign(self, sign_x: float, sign_y: float) -> Optional[Tuple[int, int]]:
        cell_x = int(sign_x // CELL_SIZE)
        cell_y = int(sign_y // CELL_SIZE)
        cx = cell_x * CELL_SIZE + CELL_SIZE / 2.0
        cy = cell_y * CELL_SIZE + CELL_SIZE / 2.0
        dx = sign_x - cx
        dy = sign_y - cy

        best_t = float('inf')
        first_line_type = None
        first_line_idx = None

        for idx, v in enumerate(VERTICAL_LINES):
            if dx == 0:
                continue
            t = (v - cx) / dx
            if t > 0 and t < best_t:
                best_t = t
                first_line_type = 'v'
                first_line_idx = idx

        for idx, h in enumerate(HORIZONTAL_LINES):
            if dy == 0:
                continue
            t = (h - cy) / dy
            if t > 0 and t < best_t:
                best_t = t
                first_line_type = 'h'
                first_line_idx = idx

        if first_line_type is None:
            self.get_logger().error(f'No line intersected for sign at ({sign_x},{sign_y})')
            return None

        if first_line_type == 'v':
            if first_line_idx % 2 == 0:
                candidates = [h for h in HORIZONTAL_LINES if h > sign_y]
            else:
                candidates = [h for h in HORIZONTAL_LINES if h < sign_y]
            if not candidates:
                return None
            second_h = min(candidates, key=lambda h: abs(h - sign_y))
            second_h_idx = HORIZONTAL_LINES.index(second_h)
            return (first_line_idx, second_h_idx)
        else:
            if first_line_idx % 2 == 0:
                candidates = [v for v in VERTICAL_LINES if v < sign_x]
            else:
                candidates = [v for v in VERTICAL_LINES if v > sign_x]
            if not candidates:
                return None
            second_v = min(candidates, key=lambda v: abs(v - sign_x))
            second_v_idx = VERTICAL_LINES.index(second_v)
            return (second_v_idx, first_line_idx)

    # ------------------- Получение кандидатов -------------------
    def _get_all_unvisited_candidates(self) -> List[Tuple[Tuple[int, int], float, float, float, float]]:
        if all(self.visited_signs):
            return []

        dir_x = math.cos(self.current_theta)
        dir_y = -math.sin(self.current_theta)

        candidates = []
        for i, visited in enumerate(self.visited_signs):
            if visited:
                continue
            sx, sy = self.all_sign_points[i]
            dx = sx - self.current_x
            dy = sy - self.current_y
            dist = math.hypot(dx, dy)
            if dist < 1e-6:
                continue
            nx = dx / dist
            ny = dy / dist
            dot = dir_x * nx + dir_y * ny
            target_vertex = self._get_target_cross_for_sign(sx, sy)
            if target_vertex is None:
                self.get_logger().warn(f'Could not compute target vertex for sign at ({sx},{sy})')
                continue
            candidates.append((target_vertex, sx, sy, dot, dist))

        candidates.sort(key=lambda x: (-x[3], x[4]))
        return candidates

    def _get_parking_candidates(self) -> List[Tuple[Tuple[int, int], float, float, float]]:
        parking_points = [(sx, sy) for (sx, sy, stype) in self.map_signs if stype == "Parking"]
        if not parking_points:
            return []

        candidates = []
        for sx, sy in parking_points:
            dist = math.hypot(sx - self.current_x, sy - self.current_y)
            target_vertex = self._get_target_cross_for_sign(sx, sy)
            if target_vertex is None:
                self.get_logger().warn(f'Could not compute target vertex for parking at ({sx},{sy})')
                continue
            candidates.append((target_vertex, sx, sy, dist))

        candidates.sort(key=lambda x: x[3])
        return candidates

    # ------------------- Принятие решения -------------------
    def decide_next_action(self):
        if self.current_route:
            action = self.current_route.pop(0)
            self.get_logger().info(f'Following route: will execute action {action} in 1 second')
            self.pause_then_do(1.0, lambda: self.execute_action(action))
            return

        final_sign = self.second_stop_sign_type if self.second_stop_sign_type != "empty" else self.first_stop_sign_type
        allowed = self._get_allowed_directions(final_sign)
        self.get_logger().info(f'Final sign type: {final_sign}, allowed directions: {allowed}')

        self._add_edges_from_candidates(allowed)

        self._log_graph_state()
        self._log_visited_signs()

        all_candidates = self._get_all_unvisited_candidates()
        if all_candidates:
            self.get_logger().info(f'Found {len(all_candidates)} unvisited sign candidates (all)')
            for target_vertex, sx, sy, score, dist in all_candidates:
                self.get_logger().info(f'Checking sign at ({sx:.0f},{sy:.0f}) -> vertex {target_vertex}, score {score:.3f}, dist {dist:.0f}')
                current_vertex = self._get_current_vertex()
                try:
                    path = nx.shortest_path(self.graph, source=current_vertex, target=target_vertex)
                    actions = []
                    for i in range(len(path)-1):
                        edges = list(self.graph.get_edge_data(path[i], path[i+1]).values())
                        if not edges:
                            raise Exception(f'No edge found between {path[i]} and {path[i+1]}')
                        actions.append(edges[0]['action'])
                    self.current_route = actions
                    self.get_logger().info(f'Found path to {target_vertex}: {path} with actions {actions}')
                    action = self.current_route.pop(0)
                    self.get_logger().info(f'Executing first action {action} after short delay')
                    self.pause_then_do(0.5, lambda: self.execute_action(action))
                    return
                except nx.NetworkXNoPath:
                    self.get_logger().warn(f'No path to {target_vertex} for sign ({sx:.0f},{sy:.0f})')
                    continue
                except Exception as e:
                    self.get_logger().error(f'Pathfinding error for {target_vertex}: {e}')
                    continue
            self.get_logger().info('No reachable unvisited sign found.')

        parking_candidates = self._get_parking_candidates()
        if parking_candidates:
            self.get_logger().info(f'Found {len(parking_candidates)} parking candidates')
            for target_vertex, sx, sy, dist in parking_candidates:
                self.get_logger().info(f'Checking parking at ({sx:.0f},{sy:.0f}) -> vertex {target_vertex}, dist {dist:.0f}')
                current_vertex = self._get_current_vertex()
                try:
                    path = nx.shortest_path(self.graph, source=current_vertex, target=target_vertex)
                    actions = []
                    for i in range(len(path)-1):
                        edges = list(self.graph.get_edge_data(path[i], path[i+1]).values())
                        if not edges:
                            raise Exception(f'No edge found between {path[i]} and {path[i+1]}')
                        actions.append(edges[0]['action'])
                    self.current_route = actions
                    self.get_logger().info(f'Found path to parking {target_vertex}: {path} with actions {actions}')
                    action = self.current_route.pop(0)
                    self.get_logger().info(f'Executing first action {action} after short delay')
                    self.pause_then_do(0.5, lambda: self.execute_action(action))
                    return
                except nx.NetworkXNoPath:
                    self.get_logger().warn(f'No path to parking at {target_vertex}')
                    continue
                except Exception as e:
                    self.get_logger().error(f'Pathfinding error for parking {target_vertex}: {e}')
                    continue
            self.get_logger().info('No reachable parking found.')

        self.get_logger().info('No reachable destinations. Stopping auto mode.')
        self.auto_mode = False

    def _log_graph_state(self):
        edges = list(self.graph.edges(data=True))
        if not edges:
            self.get_logger().info('Graph: no edges yet.')
        else:
            self.get_logger().info('Graph edges:')
            for u, v, data in edges:
                self.get_logger().info(f'  {u} -> {v} : {data["action"]}')

    def _log_visited_signs(self):
        visited_count = sum(self.visited_signs)
        total = len(self.visited_signs)
        self.get_logger().info(f'Visited signs: {visited_count}/{total}')
        unvisited = [(i, self.all_sign_points[i]) for i, v in enumerate(self.visited_signs) if not v]
        if unvisited:
            self.get_logger().info(f'Unvisited signs: {len(unvisited)}')
            for idx, (x, y) in unvisited[:10]:
                self.get_logger().info(f'  sign {idx}: ({x:.0f},{y:.0f})')
            if len(unvisited) > 10:
                self.get_logger().info(f'  ... and {len(unvisited)-10} more')

    def execute_action(self, action: str):
        if action == 'straight':
            self._go_to_farthest_intersection()
        elif action == 'right':
            self._go_right_turn()
        elif action == 'left':
            self._go_left_turn()
        else:
            self.get_logger().error(f'Unknown action: {action}')
            self.auto_mode = False

    def _go_to_farthest_intersection(self):
        candidates = self._get_intersection_candidates()
        if not candidates:
            self.get_logger().error('No intersection points ahead')
            self.auto_mode = False
            return
        candidates.sort(key=lambda p: p[2])
        farthest = candidates[-1]
        target_x, target_y = farthest[0], farthest[1]
        self._build_and_send_move_commands(target_x, target_y, turn_angle_deg=None)

    def handle_arrived_at_cross(self):
        self.get_logger().info('Arrived at intersection point.')
        if self.current_route:
            action = self.current_route.pop(0)
            self.get_logger().info(f'Continuing route: will execute action {action} in 1 second')
            self.pause_then_do(1.0, lambda: self.execute_action(action))
        else:
            self.get_logger().info('Waiting 1 second before starting new cycle...')
            self.pause_then_do(1.0, self._start_cycle_at_cross)

    def _start_cycle_at_cross(self):
        dir_x = math.cos(self.current_theta)
        dir_y = -math.sin(self.current_theta)
        all_stop_points = get_stopping_points()
        has_stop = any(
            math.hypot(px - self.current_x, py - self.current_y) <= LOOK_AHEAD_DIST and
            (dir_x*(px - self.current_x) + dir_y*(py - self.current_y)) > 0.8
            for (px, py) in all_stop_points
        )
        if not has_stop:
            self.get_logger().info('No stop points ahead on this intersection. Stopping auto mode.')
            self.auto_mode = False
            return
        self.cycle_phase = 'first_stop'
        self.find_and_move_to_stop_point(first=True)


def main(args=None):
    rclpy.init(args=args)
    node = MotionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
