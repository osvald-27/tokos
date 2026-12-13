import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'printer_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tokos',
    maintainer_email='dev@tokos.invalid',
    description='Printer description and the simulation launch files',
    license='TODO set license',
    entry_points={'console_scripts': []},
)
