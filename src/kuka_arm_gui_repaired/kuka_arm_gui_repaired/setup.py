from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'kuka_arm_gui_repaired'

setup(
    name=package_name,
    version='0.2.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('kuka_arm_gui_repaired/config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='KUKA MARK1 project',
    maintainer_email='sepehr.yy1@gmail.com',
    description='PySide6 GUI and kinematics for KUKA MARK1',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'kuka_arm_gui_repaired = kuka_arm_gui_repaired.main:main',
            'live_check = kuka_arm_gui_repaired.live_check:main',
        ],
    },
)
