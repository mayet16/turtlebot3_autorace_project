from glob import glob
import os

from setuptools import setup

package_name = 'autorace_lane'


def tree(folder):
    """data_files entries for every file below folder (keeps the sub-folders)."""
    entries = {}
    for path in glob(os.path.join(folder, '**', '*'), recursive=True):
        if os.path.isfile(path):
            target = os.path.join('share', package_name, os.path.dirname(path))
            entries.setdefault(target, []).append(path)
    return list(entries.items())


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + tree('launch') + tree('config'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mayet Bekele Sharew',
    maintainer_email='mayetbekele22@gmail.com',
    description='Part I lane following for the TurtleBot3 AutoRace',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'birdseye = autorace_lane.birdseye_node:main',
        'lane_detector = autorace_lane.lane_detector_node:main',
        'lane_benchmark = autorace_lane.benchmark_node:main',
        'lane_follower = autorace_lane.lane_follower_node:main',
        'lane_monitor = autorace_lane.monitor_node:main',
    ]},
)
