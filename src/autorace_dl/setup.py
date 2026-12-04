from setuptools import setup

package_name = 'autorace_dl'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mayet Bekele Sharew',
    maintainer_email='mayetbekele22@gmail.com',
    description='Part II deep-learning lane detector and its evaluation',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'baseline_classic = autorace_dl.baseline_classic:main',
        'lane_detector_dl = autorace_dl.lane_detector_dl_node:main',
        'prepare_dataset = autorace_dl.prepare_dataset:main',
    ]},
)
