from setuptools import find_packages, setup

import os
from glob import glob

package_name = 'gz_tf2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Pi Thanacha Choopojcharoen',
    maintainer_email='thanachachoo@gmail.com',
    description=(
        'Publishes Gazebo ground-truth model pose as ROS 2 PoseStamped and '
        'TF, for PX4 SITL simulation.'
    ),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'gz_ground_truth = gz_tf2.gz_ground_truth:main',
        ],
    },
)
