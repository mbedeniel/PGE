from glob import glob

from setuptools import find_packages, setup

package_name = 'pge_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Niel MBEDE',
    maintainer_email='ryan-niel.tayou-mbede@utoulouse.fr',
    description='The J1 cycle in Gazebo, in the twin\'s Room 315, with a kinematic cube.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cube_node = pge_gazebo.cube_node:main',
            'start_arm = pge_gazebo.start_arm:main',
        ],
    },
)
