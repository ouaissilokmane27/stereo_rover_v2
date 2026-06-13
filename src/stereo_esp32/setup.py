from setuptools import setup
import os
from glob import glob

package_name = 'stereo_esp32'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Lokmane',
    maintainer_email='lokman@todo.todo',
    description='Stereo vision node for dual ESP32-CAMs',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'stereo_node = stereo_esp32.stereo_node:main'
        ],
    },
)
