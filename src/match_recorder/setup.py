from glob import glob
import os

from setuptools import setup

package_name = 'match_recorder'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ovoleur',
    maintainer_email='maxmorlion2024@gmail.com',
    description='One complete log folder per match: rosbag, events, logs, config, version.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'match_recorder = match_recorder.recorder_node:main',
            'match_report = match_recorder.report:main',
        ],
    },
)
