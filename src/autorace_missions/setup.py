from glob import glob

from setuptools import setup

package_name = 'autorace_missions'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/templates/sim', glob('templates/sim/*.*')),
        ('share/' + package_name + '/templates/sim/negatives', glob('templates/sim/negatives/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mayet Bekele Sharew',
    maintainer_email='mayetbekele22@gmail.com',
    description='AutoRace missions: sign detection, mission manager, mission behaviours',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'sign_detector = autorace_missions.sign_detector_node:main',
        'mission_manager = autorace_missions.mission_manager_node:main',
        'sign_dataset = autorace_missions.sign_dataset_node:main',
        'sign_eval = autorace_missions.sign_eval:main',
    ]},
)
