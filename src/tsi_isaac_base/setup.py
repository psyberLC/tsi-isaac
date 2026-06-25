import os
from glob import glob
from setuptools import setup

package_name = 'tsi_isaac_base'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Mecanum base controller for the Isaac mobile manipulator.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'control_node   = tsi_isaac_base.control_node:main',
            'driver_node    = tsi_isaac_base.driver_node:main',
            'odometry_node  = tsi_isaac_base.odometry_node:main',
            'verify_motors  = tsi_isaac_base.verify_motors:main',
        ],
    },
)
