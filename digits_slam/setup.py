import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'digits_slam'


def share(directory, *patterns):
    files = []
    for pattern in patterns:
        files += glob(os.path.join(directory, pattern))
    return (os.path.join('share', package_name, directory), files)


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        share('launch', '*launch.py'),
        share('worlds', '*.wbt'),
        share('protos', '*.proto'),
        share('maps', '*.pgm', '*.yaml', '*.png'),
        share('config', '*.yaml'),
        share('urdf', '*.urdf'),
        share('rviz', '*.rviz'),
        share('scripts', '*.py', '*.sh'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='slam_toolbox mapping of TurtleBot3 in the digits 06 scene',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'lap_monitor = digits_slam.lap_monitor:main',
            'scan_reverser = digits_slam.scan_reverser:main',
        ],
    },
)
