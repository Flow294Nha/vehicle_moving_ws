from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'agv_wheel_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AGV Team',
    maintainer_email='administrator@example.com',
    description='2D LiDAR tire-circle detector producing /perception/wheel_detections and /control/target_pose.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheel_detector_node = agv_wheel_perception.wheel_detector_node:main',
            'vehicle_pose_estimator = agv_wheel_perception.vehicle_pose_estimator:main',
        ],
    },
)
