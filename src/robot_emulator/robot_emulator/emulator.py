# emulator.py - доработанный с отображением данных трансформера

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Pose2D
from std_msgs.msg import String, Float64
from nav_msgs.msg import Odometry
import tkinter as tk
from tkinter import ttk, messagebox
import threading
import math
import json
import sys
from robot_emulator.map_config import (
    FIELD_SIZE, CELL_SIZE, GRID_SIZE, HOUSE_CELLS, SIGN_POSITIONS,
    VERTICAL_LINES, HORIZONTAL_LINES, get_intersection_points,
    VERTICAL_CADR, HORIZONTAL_CADR, get_stopping_points
)

class EmulatorNode(Node):
    def __init__(self, gui_callback):
        super().__init__('emulator_node')
        self.gui_callback = gui_callback

        self.sub_position = self.create_subscription(Point, 'position', self.position_callback, 10)
        self.sub_map = self.create_subscription(String, 'map', self.map_callback, 10)
        self.sub_sign_pos = self.create_subscription(Float64, 'sign_position', self.sign_pos_callback, 10)
        self.sub_sign_type = self.create_subscription(String, 'sign_type', self.sign_type_callback, 10)
        self.sub_encoder = self.create_subscription(String, 'encoder_data', self.encoder_callback, 10)
        self.sub_data_vel = self.create_subscription(String, 'data_vel', self.vel_callback, 10)
        self.sub_motion_state = self.create_subscription(String, 'position_motion_manager', self.motion_state_callback, 10)
        # Изменённая подписка на robot_cmd – теперь Point
        self.sub_robot_cmd = self.create_subscription(Point, 'robot_cmd', self.robot_cmd_callback, 10)
        self.sub_odom = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)

        self.pub_position = self.create_publisher(Point, 'position', 10)
        self.pub_map = self.create_publisher(String, 'map', 10)
        self.pub_sign_pos = self.create_publisher(Float64, 'sign_position', 10)
        self.pub_sign_type = self.create_publisher(String, 'sign_type', 10)
        self.pub_encoder = self.create_publisher(String, 'encoder_data', 10)
        self.pub_data_vel = self.create_publisher(String, 'data_vel', 10)
        self.pub_initial_pose = self.create_publisher(Pose2D, 'initial_pose', 10)
        self.pub_start_motion = self.create_publisher(String, 'start_motion', 10)

        self.get_logger().info('Emulator Node started')

    def position_callback(self, msg):
        self.gui_callback('position', (msg.x, msg.y, msg.z))

    def map_callback(self, msg):
        self.gui_callback('map', msg.data)

    def sign_pos_callback(self, msg):
        self.gui_callback('sign_position', msg.data)

    def sign_type_callback(self, msg):
        self.gui_callback('sign_type', msg.data)

    def encoder_callback(self, msg):
        self.gui_callback('encoder_data', msg.data)

    def vel_callback(self, msg):
        self.gui_callback('data_vel', msg.data)

    def motion_state_callback(self, msg):
        self.gui_callback('motion_state', msg.data)

    def robot_cmd_callback(self, msg: Point):
        # Передаём Point в GUI
        self.gui_callback('robot_cmd', (msg.x, msg.y, msg.z))

    def odom_callback(self, msg):
        self.gui_callback('odom', (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.orientation))

    def send_message(self, topic, value):
        if topic == 'position':
            try:
                x, y, theta = map(float, value.split(','))
                msg = Point()
                msg.x = x
                msg.y = y
                msg.z = theta
                self.pub_position.publish(msg)
            except:
                self.get_logger().error('Invalid position format: x,y,theta')
        elif topic == 'map':
            msg = String()
            msg.data = value
            self.pub_map.publish(msg)
        elif topic == 'sign_position':
            try:
                msg = Float64()
                msg.data = float(value)
                self.pub_sign_pos.publish(msg)
            except:
                self.get_logger().error('Invalid float for sign_position')
        elif topic == 'sign_type':
            msg = String()
            msg.data = value
            self.pub_sign_type.publish(msg)
        elif topic == 'encoder_data':
            msg = String()
            msg.data = value
            self.pub_encoder.publish(msg)
        elif topic == 'data_vel':
            msg = String()
            msg.data = value
            self.pub_data_vel.publish(msg)
        elif topic == 'initial_pose':
            try:
                x, y, theta = map(float, value.split(','))
                msg = Pose2D()
                msg.x = x
                msg.y = y
                msg.theta = theta
                self.pub_initial_pose.publish(msg)
            except:
                self.get_logger().error('Invalid initial_pose format: x,y,theta')
        elif topic == 'start_motion':
            msg = String()
            msg.data = value
            self.pub_start_motion.publish(msg)
        else:
            self.get_logger().warn(f'Unknown topic: {topic}')

class SetupDialog:
    def __init__(self, parent, on_confirm):
        self.parent = parent
        self.on_confirm = on_confirm
        self.dialog = tk.Toplevel(parent)
        self.dialog.title("Set Initial Pose")
        self.dialog.geometry("300x200")
        self.dialog.transient(parent)
        self.dialog.grab_set()

        tk.Label(self.dialog, text="X (mm):").grid(row=0, column=0, padx=5, pady=5, sticky='e')
        self.entry_x = tk.Entry(self.dialog)
        self.entry_x.grid(row=0, column=1, padx=5, pady=5)
        self.entry_x.insert(0, "2000")

        tk.Label(self.dialog, text="Y (mm):").grid(row=1, column=0, padx=5, pady=5, sticky='e')
        self.entry_y = tk.Entry(self.dialog)
        self.entry_y.grid(row=1, column=1, padx=5, pady=5)
        self.entry_y.insert(0, "2000")

        tk.Label(self.dialog, text="Theta (deg):").grid(row=2, column=0, padx=5, pady=5, sticky='e')
        self.entry_th = tk.Entry(self.dialog)
        self.entry_th.grid(row=2, column=1, padx=5, pady=5)
        self.entry_th.insert(0, "0")

        self.btn_apply = tk.Button(self.dialog, text="Apply", command=self.apply)
        self.btn_apply.grid(row=3, column=0, padx=5, pady=10)
        self.btn_confirm = tk.Button(self.dialog, text="Confirm", command=self.confirm)
        self.btn_confirm.grid(row=3, column=1, padx=5, pady=10)

    def apply(self):
        try:
            x = float(self.entry_x.get())
            y = float(self.entry_y.get())
            theta = math.radians(float(self.entry_th.get()))
            self.on_confirm(x, y, theta, final=False)
        except ValueError:
            messagebox.showerror("Error", "Invalid numeric values")

    def confirm(self):
        try:
            x = float(self.entry_x.get())
            y = float(self.entry_y.get())
            theta = math.radians(float(self.entry_th.get()))
            self.on_confirm(x, y, theta, final=True)
            self.dialog.destroy()
        except ValueError:
            messagebox.showerror("Error", "Invalid numeric values")

class EmulatorGUI:
    def __init__(self, root, ros_node):
        self.root = root
        self.ros_node = ros_node
        self.root.title("Robot Emulator")
        self.root.geometry("1400x700")

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_theta = 0.0
        self.signs = SIGN_POSITIONS.copy()
        self.motion_state = None

        # Данные для отображения трансформера
        self.last_robot_cmd = (0.0, 0.0, 0.0)   # x, y, theta
        self.last_encoder_data = ""
        self.last_odom = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)  # x, y, qx, qy, qz, qw

        self.canvas_frame = ttk.Frame(root)
        self.canvas_frame.pack(side=tk.LEFT, padx=5, pady=5, fill=tk.BOTH, expand=True)
        self.middle_frame = ttk.Frame(root)
        self.middle_frame.pack(side=tk.LEFT, padx=5, pady=5, fill=tk.Y)
        self.right_frame = ttk.Frame(root)
        self.right_frame.pack(side=tk.LEFT, padx=5, pady=5, fill=tk.BOTH, expand=True)

        self.canvas = tk.Canvas(self.canvas_frame, bg='white', width=500, height=500)
        self.canvas.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        self.state_frame = ttk.LabelFrame(self.canvas_frame, text="Motion Manager State")
        self.state_frame.pack(side=tk.BOTTOM, fill=tk.X, pady=5)
        self.state_label = tk.Label(self.state_frame, text="Waiting for data...", font=('Courier', 10), justify=tk.LEFT)
        self.state_label.pack(padx=5, pady=5, anchor=tk.W)

        manual_frame = ttk.LabelFrame(self.middle_frame, text="Manual Send")
        manual_frame.pack(fill=tk.X, pady=5)

        ttk.Label(manual_frame, text="Topic:").pack(anchor=tk.W, padx=5, pady=2)
        self.topic_var = tk.StringVar()
        self.topic_combo = ttk.Combobox(manual_frame, textvariable=self.topic_var, state='readonly')
        self.topic_combo['values'] = ('position', 'map', 'sign_position', 'sign_type', 'encoder_data', 'data_vel', 'initial_pose', 'start_motion')
        self.topic_combo.current(0)
        self.topic_combo.pack(fill=tk.X, padx=5, pady=2)

        ttk.Label(manual_frame, text="Value:").pack(anchor=tk.W, padx=5, pady=2)
        self.value_entry = ttk.Entry(manual_frame, width=40)
        self.value_entry.pack(fill=tk.X, padx=5, pady=2)

        self.send_btn = ttk.Button(manual_frame, text="Send", command=self.send_message)
        self.send_btn.pack(pady=5)

        button_frame = ttk.Frame(manual_frame)
        button_frame.pack(pady=5)
        self.stop_btn = ttk.Button(button_frame, text="Stop", command=self.stop_system)
        self.stop_btn.pack(side=tk.LEFT, padx=5)
        self.start_motion_btn = ttk.Button(button_frame, text="Start Motion", command=self.start_motion)
        self.start_motion_btn.pack(side=tk.LEFT, padx=5)

        self.refresh_btn = ttk.Button(manual_frame, text="Refresh Map", command=self.draw_map)
        self.refresh_btn.pack(pady=5)

        # Кнопки для управления знаками
        signs_frame = ttk.Frame(manual_frame)
        signs_frame.pack(pady=5)
        self.shuffle_btn = ttk.Button(signs_frame, text="Shuffle Signs", command=self.shuffle_signs)
        self.shuffle_btn.pack(side=tk.LEFT, padx=5)
        self.reset_signs_btn = ttk.Button(signs_frame, text="Reset Signs", command=self.reset_signs)
        self.reset_signs_btn.pack(side=tk.LEFT, padx=5)

        ttk.Separator(self.middle_frame, orient='horizontal').pack(fill=tk.X, pady=10)

        quick_frame = ttk.LabelFrame(self.middle_frame, text="Quick Commands")
        quick_frame.pack(fill=tk.X, pady=5)

        forward_frame = ttk.Frame(quick_frame)
        forward_frame.pack(fill=tk.X, pady=5)
        self.btn_forward = ttk.Button(forward_frame, text="Forward", command=lambda: self.quick_send(0))
        self.btn_forward.pack(side=tk.TOP, pady=2)
        self.topic_forward_var = tk.StringVar(value='data_vel')
        self.topic_forward_combo = ttk.Combobox(forward_frame, textvariable=self.topic_forward_var,
                                                values=('data_vel', 'position', 'map', 'sign_position', 'sign_type', 'encoder_data', 'initial_pose'),
                                                state='readonly', width=15)
        self.topic_forward_combo.pack(side=tk.TOP, pady=2)
        self.entry_forward = ttk.Entry(forward_frame, width=30)
        self.entry_forward.insert(0, '{"type": "forward", "distance": 500.0}')
        self.entry_forward.pack(side=tk.TOP, pady=2)

        leftright_frame = ttk.Frame(quick_frame)
        leftright_frame.pack(fill=tk.X, pady=5)

        left_frame = ttk.Frame(leftright_frame)
        left_frame.pack(side=tk.LEFT, padx=10, expand=True)
        self.btn_left = ttk.Button(left_frame, text="Left", command=lambda: self.quick_send(1))
        self.btn_left.pack(side=tk.TOP, pady=2)
        self.topic_left_var = tk.StringVar(value='data_vel')
        self.topic_left_combo = ttk.Combobox(left_frame, textvariable=self.topic_left_var,
                                             values=('data_vel', 'position', 'map', 'sign_position', 'sign_type', 'encoder_data', 'initial_pose'),
                                             state='readonly', width=15)
        self.topic_left_combo.pack(side=tk.TOP, pady=2)
        self.entry_left = ttk.Entry(left_frame, width=30)
        self.entry_left.insert(0, '{"type": "turn", "angle": -90.0}')
        self.entry_left.pack(side=tk.TOP, pady=2)

        right_frame = ttk.Frame(leftright_frame)
        right_frame.pack(side=tk.RIGHT, padx=10, expand=True)
        self.btn_right = ttk.Button(right_frame, text="Right", command=lambda: self.quick_send(2))
        self.btn_right.pack(side=tk.TOP, pady=2)
        self.topic_right_var = tk.StringVar(value='data_vel')
        self.topic_right_combo = ttk.Combobox(right_frame, textvariable=self.topic_right_var,
                                              values=('data_vel', 'position', 'map', 'sign_position', 'sign_type', 'encoder_data', 'initial_pose'),
                                              state='readonly', width=15)
        self.topic_right_combo.pack(side=tk.TOP, pady=2)
        self.entry_right = ttk.Entry(right_frame, width=30)
        self.entry_right.insert(0, '{"type": "turn", "angle": 90.0}')
        self.entry_right.pack(side=tk.TOP, pady=2)

        backward_frame = ttk.Frame(quick_frame)
        backward_frame.pack(fill=tk.X, pady=5)
        self.btn_backward = ttk.Button(backward_frame, text="Backward", command=lambda: self.quick_send(3))
        self.btn_backward.pack(side=tk.TOP, pady=2)
        self.topic_backward_var = tk.StringVar(value='data_vel')
        self.topic_backward_combo = ttk.Combobox(backward_frame, textvariable=self.topic_backward_var,
                                                 values=('data_vel', 'position', 'map', 'sign_position', 'sign_type', 'encoder_data', 'initial_pose'),
                                                 state='readonly', width=15)
        self.topic_backward_combo.pack(side=tk.TOP, pady=2)
        self.entry_backward = ttk.Entry(backward_frame, width=30)
        self.entry_backward.insert(0, '{"type": "forward", "distance": -500.0}')
        self.entry_backward.pack(side=tk.TOP, pady=2)

        # Новый фрейм для отображения данных трансформера
        transformer_frame = ttk.LabelFrame(self.right_frame, text="Transformer Monitor")
        transformer_frame.pack(fill=tk.BOTH, expand=True, pady=5)

        self.transformer_text = tk.Text(transformer_frame, height=10, width=50, state=tk.DISABLED)
        self.transformer_text.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        log_frame = ttk.LabelFrame(self.right_frame, text="Log")
        log_frame.pack(fill=tk.BOTH, expand=True, pady=5)
        self.log_text = tk.Text(log_frame, height=20, width=50, state=tk.DISABLED)
        self.log_text.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        self.draw_map()

        self.setup_dialog = SetupDialog(root, self.on_initial_pose_set)
        self.initial_pose_sent = False

        self.update_interval = 100
        self.root.after(self.update_interval, self.update_gui)

    def quick_send(self, idx):
        if idx == 0:
            topic = self.topic_forward_var.get()
            value = self.entry_forward.get()
        elif idx == 1:
            topic = self.topic_left_var.get()
            value = self.entry_left.get()
        elif idx == 2:
            topic = self.topic_right_var.get()
            value = self.entry_right.get()
        else:
            topic = self.topic_backward_var.get()
            value = self.entry_backward.get()

        if not value:
            messagebox.showwarning("No value", "Please enter a value")
            return
        self.ros_node.send_message(topic, value)
        self.log_message(f"[Quick] Sent to {topic}: {value}")

    def on_initial_pose_set(self, x, y, theta, final):
        if final:
            self.ros_node.send_message('initial_pose', f"{x},{y},{theta}")
            self.initial_pose_sent = True
            self.log_message(f"Initial pose confirmed: x={x:.0f} mm, y={y:.0f} mm, theta={math.degrees(theta):.1f}°")
        else:
            self.robot_x = x
            self.robot_y = y
            self.robot_theta = theta
            self.draw_map()
            self.log_message(f"Preview pose: x={x:.0f} mm, y={y:.0f} mm, theta={math.degrees(theta):.1f}°")

    def stop_system(self):
        if messagebox.askyesno("Stop", "Stop all nodes and exit?"):
            self.log_message("Stopping system...")
            rclpy.shutdown()
            self.root.quit()
            sys.exit(0)

    def start_motion(self):
        self.ros_node.send_message('start_motion', '')
        self.log_message("Start motion command sent")

    def send_message(self):
        topic = self.topic_var.get()
        value = self.value_entry.get().strip()
        if not value:
            messagebox.showwarning("No value", "Please enter a value")
            return
        self.ros_node.send_message(topic, value)
        self.log_message(f"Sent to {topic}: {value}")

    def log_message(self, msg):
        self.log_text.config(state=tk.NORMAL)
        self.log_text.insert(tk.END, msg + "\n")
        self.log_text.see(tk.END)
        self.log_text.config(state=tk.DISABLED)

    def update_gui(self):
        self.draw_map()
        self.update_transformer_display()
        self.root.after(self.update_interval, self.update_gui)

    def update_transformer_display(self):
        x, y, theta = self.last_robot_cmd
        text = f"Last robot_cmd (target point): x={x:.1f} mm, y={y:.1f} mm, angle={math.degrees(theta):.1f}°\n"
        text += f"Last encoder_data: {self.last_encoder_data}\n"
        if self.last_odom:
            ox, oy, qx, qy, qz, qw = self.last_odom
            text += f"Odom: x={ox:.1f} mm, y={oy:.1f} mm, orientation quaternion: ({qx:.3f}, {qy:.3f}, {qz:.3f}, {qw:.3f})\n"
        self.transformer_text.config(state=tk.NORMAL)
        self.transformer_text.delete(1.0, tk.END)
        self.transformer_text.insert(tk.END, text)
        self.transformer_text.config(state=tk.DISABLED)

    def draw_map(self):
        self.canvas.delete("all")
        w = self.canvas.winfo_width()
        h = self.canvas.winfo_height()
        if w <= 1 or h <= 1:
            return
        scale_x = w / FIELD_SIZE
        scale_y = h / FIELD_SIZE
        scale = min(scale_x, scale_y)
        offset_x = (w - FIELD_SIZE * scale) / 2
        offset_y = (h - FIELD_SIZE * scale) / 2

        def transform(x, y):
            canvas_x = offset_x + x * scale
            canvas_y = offset_y + (FIELD_SIZE - y) * scale
            return canvas_x, canvas_y

        # Сетка
        for i in range(GRID_SIZE + 1):
            x0, y0 = transform(i * CELL_SIZE, 0)
            x1, y1 = transform(i * CELL_SIZE, FIELD_SIZE)
            self.canvas.create_line(x0, y0, x1, y1, fill='lightgray')
            x0, y0 = transform(0, i * CELL_SIZE)
            x1, y1 = transform(FIELD_SIZE, i * CELL_SIZE)
            self.canvas.create_line(x0, y0, x1, y1, fill='lightgray')

        # Дома
        for (cx, cy) in HOUSE_CELLS:
            x0 = cx * CELL_SIZE
            y0 = cy * CELL_SIZE
            x1 = x0 + CELL_SIZE
            y1 = y0 + CELL_SIZE
            x0, y0 = transform(x0, y0)
            x1, y1 = transform(x1, y1)
            self.canvas.create_rectangle(x0, y0, x1, y1, fill='brown', outline='black')

        # Знаки
        for (sx, sy, stype) in self.signs:
            x, y = transform(sx, sy)
            self.canvas.create_oval(x-4, y-4, x+4, y+4, fill='red', outline='black')
            if stype != "empty":
                self.canvas.create_text(x+6, y-6, text=stype[:3], anchor='nw', font=('Arial', 8))

        # Рельсы (синий пунктир) и их пересечения (жёлтые точки)
        for v in VERTICAL_LINES:
            x0, y0 = transform(v, 0)
            x1, y1 = transform(v, FIELD_SIZE)
            self.canvas.create_line(x0, y0, x1, y1, fill='blue', width=1, dash=(5, 5))
        for h in HORIZONTAL_LINES:
            x0, y0 = transform(0, h)
            x1, y1 = transform(FIELD_SIZE, h)
            self.canvas.create_line(x0, y0, x1, y1, fill='blue', width=1, dash=(5, 5))
        for (px, py) in get_intersection_points():
            x, y = transform(px, py)
            self.canvas.create_oval(x-3, y-3, x+3, y+3, fill='yellow', outline='black')

        # Линии стоп-кадров (зелёный пунктир)
        for v in VERTICAL_CADR:
            x0, y0 = transform(v, 0)
            x1, y1 = transform(v, FIELD_SIZE)
            self.canvas.create_line(x0, y0, x1, y1, fill='yellow', width=1, dash=(3, 5))
        for h in HORIZONTAL_CADR:
            x0, y0 = transform(0, h)
            x1, y1 = transform(FIELD_SIZE, h)
            self.canvas.create_line(x0, y0, x1, y1, fill='yellow', width=1, dash=(3, 5))

        # Точки остановок (малиновые кружки)
        for (px, py) in get_stopping_points():
            x, y = transform(px, py)
            self.canvas.create_oval(x-3, y-3, x+3, y+3, fill='blue', outline='black')

        # Робот
        rx, ry = transform(self.robot_x, self.robot_y)
        self.canvas.create_oval(rx-8, ry-8, rx+8, ry+8, fill='blue', outline='black')
        angle = self.robot_theta
        arrow_len = 15
        end_x = rx + arrow_len * math.cos(angle)
        end_y = ry + arrow_len * math.sin(angle)
        self.canvas.create_line(rx, ry, end_x, end_y, fill='red', width=2)

    def update_robot_position(self, x, y, theta):
        self.robot_x = x
        self.robot_y = y
        self.robot_theta = theta
        self.log_message(f"Position updated: x={x:.0f} mm, y={y:.0f} mm, theta={theta:.3f} rad")
        self.draw_map()

    def update_map(self, map_data):
        try:
            data = json.loads(map_data)
            signs = data.get('signs', [])
            # Преобразуем в кортежи (x, y, type)
            self.signs = [(s[0], s[1], s[2]) for s in signs]
            self.draw_map()
            self.log_message(f"Map updated: {len(signs)} signs")
        except:
            self.log_message("Invalid map data received")

    def update_sign_position(self, dist):
        self.log_message(f"Sign position received: distance={dist} mm")

    def update_sign_type(self, stype):
        self.log_message(f"Sign type received: {stype}")

    def update_encoder_data(self, data):
        self.last_encoder_data = data
        self.log_message(f"Encoder data received: {data}")

    def update_data_vel(self, data):
        self.log_message(f"Data vel received: {data}")

    def update_motion_state(self, data):
        try:
            state = json.loads(data)
            self.motion_state = state
            text = (f"Position: ({state['x']:.0f}, {state['y']:.0f})\n"
                    f"Cell: ({state['cell_x']}, {state['cell_y']}) {state['cell_type']}\n"
                    f"Lines: v{state['v_idx']} (x={VERTICAL_LINES[state['v_idx']]}), "
                    f"h{state['h_idx']} (y={HORIZONTAL_LINES[state['h_idx']]})")
            self.state_label.config(text=text)
            self.log_message(f"Motion state: {data}")
            self.draw_map()
        except:
            self.log_message("Invalid motion state data")

    def update_robot_cmd(self, point):
        # point: (x, y, theta)
        self.last_robot_cmd = point
        self.log_message(f"robot_cmd (target point): x={point[0]:.1f} mm, y={point[1]:.1f} mm, angle={math.degrees(point[2]):.1f}°")

    def update_odom(self, x, y, orientation):
        # orientation: geometry_msgs/Quaternion
        self.last_odom = (x, y, orientation.x, orientation.y, orientation.z, orientation.w)
        self.log_message(f"odom: x={x:.1f} mm, y={y:.1f} mm, orientation: ({orientation.x:.3f}, {orientation.y:.3f}, {orientation.z:.3f}, {orientation.w:.3f})")

    # ----- Методы для управления знаками -----
    def shuffle_signs(self):
        from robot_emulator.map_config import generate_random_signs, SIGN_POSITIONS
        new_signs = generate_random_signs(SIGN_POSITIONS)
        self.signs = new_signs
        self.publish_map()
        self.log_message("Signs shuffled randomly")
        self.draw_map()

    def reset_signs(self):
        from robot_emulator.map_config import SIGN_POSITIONS
        self.signs = [(x, y, "empty") for (x, y, _) in SIGN_POSITIONS]
        self.publish_map()
        self.log_message("Signs reset to empty")
        self.draw_map()

    def publish_map(self):
        map_data = {
            'width': 4000,
            'height': 4000,
            'resolution': 1.0,
            'obstacles': [(1,3), (1,1), (3,3), (3,1)],
            'signs': [[x, y, t] for (x, y, t) in self.signs]
        }
        self.ros_node.send_message('map', json.dumps(map_data))

def main(args=None):
    rclpy.init(args=args)
    root = tk.Tk()

    def gui_callback(msg_type, value):
        if msg_type == 'position':
            root.after(0, lambda: gui.update_robot_position(*value))
        elif msg_type == 'map':
            root.after(0, lambda: gui.update_map(value))
        elif msg_type == 'sign_position':
            root.after(0, lambda: gui.update_sign_position(value))
        elif msg_type == 'sign_type':
            root.after(0, lambda: gui.update_sign_type(value))
        elif msg_type == 'encoder_data':
            root.after(0, lambda: gui.update_encoder_data(value))
        elif msg_type == 'data_vel':
            root.after(0, lambda: gui.update_data_vel(value))
        elif msg_type == 'motion_state':
            root.after(0, lambda: gui.update_motion_state(value))
        elif msg_type == 'robot_cmd':
            root.after(0, lambda: gui.update_robot_cmd(value))
        elif msg_type == 'odom':
            # value is (x, y, orientation)
            root.after(0, lambda: gui.update_odom(*value))

    ros_node = EmulatorNode(gui_callback)
    gui = EmulatorGUI(root, ros_node)

    def spin():
        rclpy.spin(ros_node)
    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()

    root.mainloop()
    ros_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
