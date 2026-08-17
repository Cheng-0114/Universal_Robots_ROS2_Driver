from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ur_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lbb',
    maintainer_email='sunlin.112@jd.com',
    description='UR bridge nodes: forward gello teleop joint commands to UR position controller via topics',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            f'gello_ur_bridge = {package_name}.gello_ur_bridge:main',
            f'joint_state_reorder = {package_name}.joint_state_reorder:main',
            f'robotiq_gripper_bridge = {package_name}.robotiq_gripper_bridge:main',
        ],
    },
)
