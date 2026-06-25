import os
from glob import glob
from setuptools import setup

package_name = 'tsi_isaac_web'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    # Ship the web/ subdirectory (HTML, CSS, etc.) inside the
    # installed Python package so web_node can locate index.html
    # via os.path.dirname(__file__).
    package_data={
        package_name: ['web/*.html', 'web/*.css', 'web/*.js'],
    },
    include_package_data=True,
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
    zip_safe=False,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Phone web UI for the Isaac mobile manipulator.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'web_node = tsi_isaac_web.web_node:main',
        ],
    },
)
