#!/usr/bin/env python3
# sign_editor.py - Редактор знаков с фиксированным масштабом 600x600.
# Координаты хранятся в миллиметрах (0..4000), отображение масштабируется.

import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import math
import random
import os
import sys
from PIL import Image, ImageTk  # требуется pillow

# ========== Попытка загрузить конфигурацию из map_config ==========
try:
    sys.path.insert(0, os.path.dirname(__file__))
    from map_config import (
        FIELD_SIZE, CELL_SIZE, HOUSE_CELLS,
        SIGN_POSITIONS, generate_random_signs
    )
    _loaded_signs = [(x, y, t) for (x, y, t) in SIGN_POSITIONS]
    _from_config = True
except (ImportError, AttributeError) as e:
    print(f"Не удалось загрузить map_config: {e}")
    print("Использую встроенные параметры по умолчанию.")
    FIELD_SIZE = 4000
    CELL_SIZE = 800
    HOUSE_CELLS = [(1, 3), (1, 1), (3, 3), (3, 1)]
    RELATIVE_SIGN_POSITIONS = [(100, 300), (100, 500), (300, 100), (300, 700),
                               (500, 100), (500, 700), (700, 300), (700, 500)]
    def cell_to_coords(cx, cy):
        return cx * CELL_SIZE, cy * CELL_SIZE
    BASE_SIGN_POSITIONS = []
    for (cx, cy) in HOUSE_CELLS:
        x0, y0 = cell_to_coords(cx, cy)
        for rel_x, rel_y in RELATIVE_SIGN_POSITIONS:
            BASE_SIGN_POSITIONS.append((x0 + rel_x, y0 + rel_y))
    _loaded_signs = [(x, y, "empty") for (x, y) in BASE_SIGN_POSITIONS]
    _from_config = False
    def generate_random_signs(sign_positions, min_signs=8, max_signs=16):
        other_types = ["Forward_Only", "Left_Only", "Right_Only", "No_Left", "No_Right", "Danger"]
        total = random.randint(max(2, min_signs), max_signs)
        types = ['Parking']
        num_bus = random.randint(1, min(4, total - 1))
        types.extend(['Bus_Station'] * num_bus)
        remaining = total - 1 - num_bus
        types.extend(random.choices(other_types, k=remaining))
        random.shuffle(types)
        indices = random.sample(range(len(sign_positions)), total)
        new_signs = []
        for i, (x, y, _) in enumerate(sign_positions):
            if i in indices:
                new_signs.append((x, y, types.pop()))
            else:
                new_signs.append((x, y, "empty"))
        return new_signs

# ========== Типы знаков ==========
SIGN_TYPES = [
    "empty",
    "Parking",
    "Bus_Station",
    "Forward_Only",
    "Left_Only",
    "Right_Only",
    "No_Left",
    "No_Right",
    "Danger"
]

# ========== Загрузка иконок ==========
ICON_DIR = "icons"  # папка с картинками
icon_cache = {}     # кэш для PhotoImage

def load_icon(stype, size=30):
    """Загружает иконку для типа знака, если файл существует, иначе None"""
    if stype == "empty":
        return None
    if stype in icon_cache:
        return icon_cache[stype]
    filename = os.path.join(ICON_DIR, f"{stype}.png")
    if os.path.exists(filename):
        try:
            img = Image.open(filename)
            img = img.resize((size, size), Image.Resampling.LANCZOS)
            photo = ImageTk.PhotoImage(img)
            icon_cache[stype] = photo
            return photo
        except Exception as e:
            print(f"Не удалось загрузить {filename}: {e}")
    return None

# ========== GUI редактора ==========
class SignEditorGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Редактор дорожных знаков (с иконками, фикс. масштаб)")
        self.root.geometry("1400x800")

        self.signs = _loaded_signs.copy()
        self.current_type = "Parking"

        # Фиксированные размеры холста 600x600 пикселей
        self.canvas_width = 600
        self.canvas_height = 600

        # Масштаб: от 0..FIELD_SIZE к пикселям
        self.scale = self.canvas_width / FIELD_SIZE  # 600 / 4000 = 0.15
        self.offset_x = 0.0
        self.offset_y = 0.0

        self.type_buttons = {}

        self.create_widgets()
        self.draw_map()

    def create_widgets(self):
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # Левая часть: холст фиксированного размера
        left_frame = ttk.Frame(main_frame)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Создаём Canvas с заданными размерами, чтобы он не менялся
        self.canvas = tk.Canvas(left_frame, width=self.canvas_width, height=self.canvas_height, bg='white')
        self.canvas.pack(side=tk.TOP, padx=5, pady=5)
        self.canvas.bind("<Button-1>", self.on_canvas_click)

        # Правая панель
        right_frame = ttk.Frame(main_frame, width=350)
        right_frame.pack(side=tk.RIGHT, fill=tk.Y, padx=5, pady=5)

        # Панель выбора типа
        type_frame = ttk.LabelFrame(right_frame, text="Типы знаков")
        type_frame.pack(fill=tk.X, pady=5)

        for i, stype in enumerate(SIGN_TYPES):
            btn = ttk.Button(type_frame, text=stype,
                             command=lambda t=stype: self.set_current_type(t))
            btn.grid(row=i//3, column=i%3, padx=2, pady=2, sticky='ew')
            self.type_buttons[stype] = btn
        type_frame.columnconfigure(0, weight=1)
        type_frame.columnconfigure(1, weight=1)
        type_frame.columnconfigure(2, weight=1)

        self.type_label = ttk.Label(right_frame, text=f"Текущий тип: {self.current_type}", font=('Arial', 10, 'bold'))
        self.type_label.pack(pady=5)

        # Кнопки действий
        action_frame = ttk.LabelFrame(right_frame, text="Действия")
        action_frame.pack(fill=tk.X, pady=5)

        ttk.Button(action_frame, text="Сохранить в файл", command=self.save_to_file).pack(fill=tk.X, pady=2)
        ttk.Button(action_frame, text="Сбросить все знаки", command=self.reset_signs).pack(fill=tk.X, pady=2)
        ttk.Button(action_frame, text="Случайные знаки", command=self.randomize_signs).pack(fill=tk.X, pady=2)
        ttk.Button(action_frame, text="Обновить карту", command=self.draw_map).pack(fill=tk.X, pady=2)

        # Текстовое поле для конфигурации
        text_frame = ttk.LabelFrame(right_frame, text="Текущая конфигурация (Python)")
        text_frame.pack(fill=tk.BOTH, expand=True, pady=5)

        self.config_text = tk.Text(text_frame, height=15, wrap=tk.WORD)
        self.config_text.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        self.update_config_display()

    def set_current_type(self, stype):
        self.current_type = stype
        self.type_label.config(text=f"Текущий тип: {stype}")
        for t, btn in self.type_buttons.items():
            if t == stype:
                btn.config(relief=tk.SUNKEN)
            else:
                btn.config(relief=tk.RAISED)

    def to_canvas(self, x, y):
        """Преобразует мировые координаты (мм) в пиксели canvas (0..600)."""
        canvas_x = x * self.scale
        canvas_y = self.canvas_height - y * self.scale  # Y перевёрнут: низ холста = 0 мм
        return canvas_x, canvas_y

    def to_world(self, canvas_x, canvas_y):
        """Преобразует пиксели canvas в мировые координаты (мм)."""
        world_x = canvas_x / self.scale
        world_y = (self.canvas_height - canvas_y) / self.scale
        return world_x, world_y

    def get_best_text_position(self, sign_idx, canvas_x, canvas_y, radius=15):
        """Определяет лучшее место для подписи (сверху/снизу/слева/справа)"""
        other_signs = [(i, s) for i, s in enumerate(self.signs) if i != sign_idx and s[2] != "empty"]
        offsets = [
            ("right",  radius + 4, 0),
            ("left",  -radius - 4, 0),
            ("bottom", 0, radius + 4),
            ("top",    0, -radius - 4)
        ]
        best_dir = "right"
        best_dist = -1
        for name, dx, dy in offsets:
            test_x = canvas_x + dx
            test_y = canvas_y + dy
            overlap = False
            for _, (sx, sy, _) in other_signs:
                ox, oy = self.to_canvas(sx, sy)
                if math.hypot(test_x - ox, test_y - oy) < radius + 5:
                    overlap = True
                    break
            if not overlap:
                min_dist = 1e9
                for _, (sx, sy, _) in other_signs:
                    ox, oy = self.to_canvas(sx, sy)
                    d = math.hypot(test_x - ox, test_y - oy)
                    min_dist = min(min_dist, d)
                if min_dist > best_dist:
                    best_dist = min_dist
                    best_dir = name
        return best_dir

    def draw_map(self):
        self.canvas.delete("all")

        # 1. Сетка на основе клеток (800x800 мм)
        for i in range(0, FIELD_SIZE + 1, CELL_SIZE):
            # Вертикальные линии
            x0, y0 = self.to_canvas(i, 0)
            x1, y1 = self.to_canvas(i, FIELD_SIZE)
            self.canvas.create_line(x0, y0, x1, y1, fill='lightgray', width=1)
            # Горизонтальные линии
            x0, y0 = self.to_canvas(0, i)
            x1, y1 = self.to_canvas(FIELD_SIZE, i)
            self.canvas.create_line(x0, y0, x1, y1, fill='lightgray', width=1)

        # 2. Дома
        for (cx, cy) in HOUSE_CELLS:
            x0 = cx * CELL_SIZE
            y0 = cy * CELL_SIZE
            x1 = x0 + CELL_SIZE
            y1 = y0 + CELL_SIZE
            x0, y0 = self.to_canvas(x0, y0)
            x1, y1 = self.to_canvas(x1, y1)
            self.canvas.create_rectangle(x0, y0, x1, y1, fill='brown', outline='black')

        # 3. Знаки
        for idx, (sx, sy, stype) in enumerate(self.signs):
            x, y = self.to_canvas(sx, sy)
            if stype != "empty":
                # Непустой знак: иконка или круг радиусом 15
                radius = 15
                icon = load_icon(stype, size=30)
                if icon:
                    self.canvas.create_image(x, y, image=icon, anchor=tk.CENTER)
                else:
                    self.canvas.create_oval(x-radius, y-radius, x+radius, y+radius,
                                            fill='red', outline='black')
                    self.canvas.create_text(x, y, text=stype[:3], anchor='center', font=('Arial', 9))

                # Определяем позицию для подписи
                text_pos = self.get_best_text_position(idx, x, y, radius)
                if text_pos == "right":
                    text_x = x + radius + 4
                    text_y = y
                    anchor = 'w'
                elif text_pos == "left":
                    text_x = x - radius - 4
                    text_y = y
                    anchor = 'e'
                elif text_pos == "bottom":
                    text_x = x
                    text_y = y + radius + 4
                    anchor = 'n'
                else:  # top
                    text_x = x
                    text_y = y - radius - 4
                    anchor = 's'

                self.canvas.create_text(text_x, text_y, text=stype, anchor=anchor,
                                        font=('Arial', 9), fill='black')
            else:
                # Пустой знак: серый круг радиусом 10
                radius = 10
                self.canvas.create_oval(x-radius, y-radius, x+radius, y+radius,
                                        fill='lightgray', outline='gray')
                self.canvas.create_text(x, y, text="?", anchor='center', font=('Arial', 9))

    def on_canvas_click(self, event):
        world_x, world_y = self.to_world(event.x, event.y)
        min_dist = 40  # порог в мм
        best_idx = -1
        for i, (sx, sy, _) in enumerate(self.signs):
            dist = math.hypot(world_x - sx, world_y - sy)
            if dist < min_dist:
                min_dist = dist
                best_idx = i
        if best_idx != -1:
            self.signs[best_idx] = (self.signs[best_idx][0], self.signs[best_idx][1], self.current_type)
            self.draw_map()
            self.update_config_display()

    def update_config_display(self):
        lines = ["SIGN_POSITIONS = ["]
        for (x, y, t) in self.signs:
            lines.append(f"    ({x:.1f}, {y:.1f}, \"{t}\"),")
        lines.append("]")
        self.config_text.delete(1.0, tk.END)
        self.config_text.insert(tk.END, "\n".join(lines))

    def save_to_file(self):
        filename = filedialog.asksaveasfilename(
            defaultextension=".py",
            filetypes=[("Python files", "*.py"), ("All files", "*.*")],
            title="Сохранить конфигурацию знаков"
        )
        if filename:
            try:
                with open(filename, 'w', encoding='utf-8') as f:
                    f.write("# Generated by sign_editor.py\n")
                    f.write("SIGN_POSITIONS = [\n")
                    for (x, y, t) in self.signs:
                        f.write(f"    ({x:.1f}, {y:.1f}, \"{t}\"),\n")
                    f.write("]\n")
                messagebox.showinfo("Успех", f"Конфигурация сохранена в {filename}")
            except Exception as e:
                messagebox.showerror("Ошибка", f"Не удалось сохранить файл: {e}")

    def reset_signs(self):
        if messagebox.askyesno("Подтверждение", "Сбросить все знаки на пустые?"):
            self.signs = [(x, y, "empty") for (x, y, _) in self.signs]
            self.draw_map()
            self.update_config_display()

    def randomize_signs(self):
        if messagebox.askyesno("Подтверждение", "Сгенерировать случайные знаки?"):
            new_signs = generate_random_signs(self.signs)
            self.signs = new_signs
            self.draw_map()
            self.update_config_display()

def main():
    root = tk.Tk()
    app = SignEditorGUI(root)
    root.mainloop()

if __name__ == "__main__":
    main()
