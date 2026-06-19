#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/robot_emulator/install/setup.bash
source ~/robot_emulator/venv/bin/activate
export PYTHONPATH=~/robot_emulator/src/robot_emulator:$PYTHONPATH
exec python3 ~/robot_emulator/src/robot_emulator/robot_emulator/sign_detection.py "$@"
