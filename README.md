# ROS 2 Robot Emulator Course Project

Проект для курсовой работы по дисциплине "Основы мобильной робототехники": автономная доставка условных пассажиров из зон посадки в зону высадки. Решение собрано как ROS 2 workspace с пакетом `robot_emulator`, YOLOv8-детектором дорожных знаков, навигацией, планировщиком движения и графическим эмулятором.

## Что внутри

```text
.
├── src/robot_emulator/        # ROS 2 Python-пакет
├── models/                    # место для модели YOLOv8
├── config/                    # параметры калибровки камеры
├── scripts/                   # вспомогательные скрипты запуска
├── docs/                      # текст курсовой работы
└── media/                     # скриншоты и видео демонстрации
```

В репозитории хранится калибровка `camera_params.npz`. Сам файл модели не хранится в git: его нужно положить вручную в `models/yolo_best_50epochs.pt`.

## Основные узлы

- `sign_detection` распознает дорожные знаки по изображению с камеры через YOLOv8, вычисляет расстояние до знака и публикует `/sign_type`, `/sign_distance`, при включенной отладке - `/debug_image`.
- `nav2` хранит карту, положение робота и обновляет координаты по данным энкодеров.
- `motion_manager` строит маршрут, посещает точки остановок, учитывает ограничения от знаков и управляет автономным движением.
- `transformer_node` переводит команды движения в абсолютные целевые точки для драйвера.
- `arduino_bridge` является заглушкой драйвера робота и подтверждает выполнение команд.
- `emulator` показывает карту, робота, знаки, состояние узлов и позволяет управлять демонстрацией через GUI.

## Требования

Проверялось и описывалось для:

- ROS 2 Jazzy
- Python 3
- `colcon`
- `rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`
- `python3-networkx`
- `tkinter`
- `opencv-python`, `cv_bridge`
- `torch`, `ultralytics`
- USB-камера и пакет `usb_cam` для реальной детекции

Для YOLO-части удобно использовать виртуальное окружение с доступом к системным пакетам ROS:

```bash
python3 -m venv venv --system-site-packages
source venv/bin/activate
pip install torch ultralytics opencv-python "numpy<2"
touch venv/COLCON_IGNORE
```

Ограничение `numpy<2` нужно из-за совместимости `cv_bridge` из ROS 2 с NumPy 1.x.

## Сборка

Из корня workspace:

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

## Запуск эмулятора

Все основные узлы запускаются через launch-файл:

```bash
ros2 launch robot_emulator emulator.launch.py
```

После запуска в GUI можно задать начальную позу, расставить или перемешать знаки и нажать `Start Motion` для автономного движения.

## Запуск детектора знаков

Если детектор запускается отдельно, можно явно передать пути к модели и калибровке:

```bash
ros2 run robot_emulator sign_detection --ros-args \
  -p model_path:=models/yolo_best_50epochs.pt \
  -p camera_params_file:=config/camera_params.npz \
  -p publish_debug:=true
```

Скрипт `scripts/run_detector.sh` перенесен из приложения без изменения логики. Он предполагает, что workspace находится в `~/robot_emulator`; при другом расположении нужно поправить пути внутри скрипта или клонировать проект в этот каталог.

Пример запуска USB-камеры:

```bash
ros2 run usb_cam usb_cam_node_exe --ros-args \
  -p video_device:=/dev/video0 \
  -p pixel_format:=mjpeg2rgb \
  -p image_width:=640 \
  -p image_height:=480 \
  -p framerate:=30.0
```

## Топики

Ключевые топики системы:

- `/image_raw` - входной видеопоток с камеры.
- `/sign_type`, `/sign_distance` - результат распознавания знака.
- `/debug_image` - отладочное изображение детектора.
- `/position`, `/map` - положение робота и карта.
- `/initial_pose`, `/start_motion` - начальная поза и команда запуска движения.
- `/data_vel` - команды движения от планировщика.
- `/robot_cmd`, `/robot_cmd_status` - целевая точка для драйвера и статус выполнения.
- `/encoder_data`, `/odom` - данные перемещения и одометрия.
- `/position_motion_manager` - состояние планировщика для GUI.

## Материалы

- `docs/Курсовая работа ros2.doc` - текст курсовой работы.
- `media/screenshots/детекция знаков 1.jpg` - пример детекции.
- `media/videos/` - демонстрации работы эмулятора, расстановки знаков и движения реальной машины.
- `src/robot_emulator/robot_emulator/README.md` - подробное описание архитектуры узлов и сообщений.
- `src/robot_emulator/robot_emulator/instuction_for_YOLO.md` - заметки по внедрению YOLOv8.

## Модель YOLO

Файл `models/yolo_best_50epochs.pt` занимает около 84 МБ и добавлен в `.gitignore`, чтобы не раздувать репозиторий. Для запуска детектора положите модель в этот путь вручную:

```text
models/yolo_best_50epochs.pt
```

При необходимости модель можно хранить отдельно в GitHub Releases, Google Drive, Яндекс Диске или подключить Git LFS.
