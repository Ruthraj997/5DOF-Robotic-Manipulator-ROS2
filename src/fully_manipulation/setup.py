import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'fully_manipulation'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ruthraj Gullapelli',
    maintainer_email='ruthrajgullapelli7@gmail.com',
    description='Pick-and-place manipulation package for 5-DOF fully_manipulator',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'object_tracker = fully_manipulation.object_tracker:main',
            'pick_and_place = fully_manipulation.pick_and_place:main',
            'control_panel = fully_manipulation.control_panel:main',
        ],
    },
)
