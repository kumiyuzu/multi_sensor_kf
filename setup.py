# SPDX-FileCopyrightText: 2026 Yuzuki KUMITA
# SPDX-License-Identifier: BSD-3-Clause

from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'multi_sensor_kf'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yuzuki KUMITA',
    maintainer_email='your_email@example.com',
    description='1D Kalman filter node for fusing multiple range sensors.',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sensor_fusion_node = multi_sensor_kf.sensor_fusion_node:main',
        ],
    },
)
