from glob import glob
import os

from setuptools import setup

package_name = 'wheel_leg_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml']),
        # 如果后面要加 launch 文件，放开下面这行
        # (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RM Team',
    maintainer_email='rm@example.com',
    description='轮腿平衡机器人控制器节点（大作业）',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # 命令名 = 模块:入口函数  ->  ros2 run wheel_leg_controller wheel_leg_controller
            'wheel_leg_controller = wheel_leg_controller.wheel_leg_controller:main',
        ],
    },
)
