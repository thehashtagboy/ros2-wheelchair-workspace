from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'waypoint_follower'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='thehashtagboy',
    maintainer_email='thehashtagboy@example.com',
    description='Constant-speed lightweight waypoint follower for A-to-B wheelchair demo.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_follower_node = waypoint_follower.waypoint_follower_node:main',
            'lightweight_planner_node = waypoint_follower.lightweight_planner_node:main',
        ],
    },
)
