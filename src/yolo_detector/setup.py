import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'yolo_detector'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='muhammet',
    maintainer_email='muhammet@todo.todo',
    description='Merkeziyetsiz Suru IHA Arama-Kurtarma YOLOv8, Geodezik WGS84 ve Otonom Boustrophedon Paketi',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'detector = yolo_detector.detector_node:main',
            'teleop = yolo_detector.teleop_drone:main',
            'geodetic_converter = yolo_detector.geodetic_converter_node:main',
            'sweeper = yolo_detector.autonomous_sweeper_node:main',
        ],
    },
)
