from glob import glob
from setuptools import setup

name = 'aruco_bringup'
setup(
    name=name, version='0.1.0',
    packages=[name, name + '.drivers'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='tmd', maintainer_email='tmd@todo.todo',
    description='aruco_finder hardware nodes', license='MIT',
    entry_points={'console_scripts': [
        'pico_node = aruco_bringup.pico_node:main',
        'lidar_node = aruco_bringup.lidar_node:main',
        'sensors_node = aruco_bringup.sensors_node:main',
        'odometry_node = aruco_bringup.odometry_node:main',
    ]},
)
