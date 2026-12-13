from setuptools import find_packages, setup

package_name = 'fault_injector'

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
    description='Timed fault injection from scenario files',
    license='TODO set license',
    entry_points={
        'console_scripts': [
            'fault_node = fault_injector.fault_node:main'
        ],
    },
)
