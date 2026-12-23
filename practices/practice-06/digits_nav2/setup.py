from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'digits_nav2'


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
        share('maps', '*.pgm', '*.yaml'),
        share('config', '*.yaml'),
        share('behavior_trees', '*.xml'),
        share('urdf', '*.urdf'),
        share('rviz', '*.rviz'),
        share('scripts', '*.py'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='Nav2 navigation of TurtleBot3 around the digits 0 and 6',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'nav_experiment = digits_nav2.nav_experiment:main',
            'run_series = digits_nav2.run_series:main',
            'analyze_results = digits_nav2.analyze_results:main',
        ],
    },
)
