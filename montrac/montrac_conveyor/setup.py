from setuptools import find_packages, setup

package_name = 'montrac_conveyor'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Niel MBEDE',
    maintainer_email='ryan-niel.tayou-mbede@utoulouse.fr',
    description='ROS 2 interfaces of the Montrac above ros2_control: devices and shuttle supervision.',
    license='Apache-2.0 AND MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'conveyor_node = montrac_conveyor.conveyor_node:main',
        ],
    },
)
