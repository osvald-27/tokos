from setuptools import find_packages, setup

package_name = 'controller_emulator'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tokos',
    maintainer_email='dev@tokos.invalid',
    description='Software UNO and HIL serial plant-link bridge',
    license='TODO set license',
    entry_points={
        'console_scripts': [
            'controller_node = controller_emulator.controller_node:main',
            'plant_link_node = controller_emulator.plant_link_node:main',
        ],
    },
)
