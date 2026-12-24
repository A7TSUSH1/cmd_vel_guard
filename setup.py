# SPDX-FileCopyrightText: 2026 Atsushi Yamatomi
# SPDX-License-Identifier: BSD-3-Clause

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'cmd_vel_guard'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Atsushi Yamatomi',
    maintainer_email='s25c1122kz@chibatech.ac.jp',
    description=(
        'Multi-stage safety velocity filter package for ROS 2 mobile robots'
    ),
    license='BSD-3-Clause',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'velocity_guard = cmd_vel_guard.velocity_guard:main',
            'status_monitor = cmd_vel_guard.status_monitor:main',
        ],
    },
)