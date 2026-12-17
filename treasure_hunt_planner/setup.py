from glob import glob
from setuptools import setup

package_name = 'treasure_hunt_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/pddl', glob('pddl/*.pddl')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/scripts', glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Group',
    maintainer_email='todo@todo.todo',
    description='PlanSys2 treasure hunt (Assignment 2)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'action_executors = treasure_hunt_planner.action_executors:main',
            'mission_controller = treasure_hunt_planner.mission_controller:main',
        ],
    },
)
