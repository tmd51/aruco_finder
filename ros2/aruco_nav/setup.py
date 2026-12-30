from glob import glob
from setuptools import setup

name = 'aruco_nav'
setup(
    name=name, version='0.3.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='tmd', maintainer_email='tmd@todo.todo',
    description='aruco_finder localiser, mapping and survey', license='MIT',
    entry_points={'console_scripts': [
        'localiser_node = aruco_nav.localiser_node:main',
        'tags_node = aruco_nav.tags_node:main',
        'survey_node = aruco_nav.survey_node:main',
        'race_node = aruco_nav.race_node:main']},
)
