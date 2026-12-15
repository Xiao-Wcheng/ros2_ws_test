from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'rebar_navigation'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz'),
        ),
        (
            os.path.join('share', package_name, 'maps'),
            glob('maps/*'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros',
    maintainer_email='ros@todo.todo',
    description=(
        'SLAM integration and orthogonal laser obstacle avoidance for the '
        'steel-rebar binding robot.'
    ),
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'detour_manager = rebar_navigation.detour_manager_node:main',
            'execute_real = rebar_navigation.real_executor_node:main',
        ],
    },
)
