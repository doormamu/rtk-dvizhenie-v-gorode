from setuptools import setup

package_name = 'robot_emulator'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/emulator.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='Robot emulator with GUI for testing ROS2 nodes',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sign_detection = robot_emulator.sign_detection:main',
            'nav2 = robot_emulator.nav2:main',
            'motion_manager = robot_emulator.motion_manager:main',
            'arduino_bridge = robot_emulator.arduino_bridge:main',
            'transformer_node = robot_emulator.transformer_node:main',
            'emulator = robot_emulator.emulator:main',
        ],
    },
)
