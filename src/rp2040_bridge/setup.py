from glob import glob

from setuptools import setup

package_name = 'rp2040_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'PROTOCOL.md']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ovoleur',
    maintainer_email='maxmorlion2024@gmail.com',
    description='Serial bridge to the RP2040: pumps, PWM servos, start cord, power state, pose.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rp2040_bridge = rp2040_bridge.bridge_node:main',
            'rp2040_sim = rp2040_bridge.simulator:main',
        ],
    },
)
