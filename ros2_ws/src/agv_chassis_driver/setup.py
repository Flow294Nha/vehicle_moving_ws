from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'agv_chassis_driver'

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
    maintainer='yxz17395-del',
    maintainer_email='yxz17395@gmail.com',
    description='Mockable STM32 chassis driver and safety supervisor conforming to agv_interfaces v0.4.0.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'stm32_chassis_driver = agv_chassis_driver.stm32_driver_node:main',
        ],
    },
)
