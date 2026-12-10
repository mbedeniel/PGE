from glob import glob

from setuptools import find_packages, setup

package_name = 'pge_orchestrator'

setup(
    name=package_name,
    version='0.3.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Niel MBEDE',
    maintainer_email='ryan-niel.tayou-mbede@utoulouse.fr',
    description='Orchestrator of the J1 cycle (Yaskawa pick and place, Montrac shuttle) with a '
                'safety monitor; HMI services and state topic; fake cell for tests.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'orchestrator = pge_orchestrator.orchestrator_node:main',
            'fake_cell = pge_orchestrator.fake_cell:main',
        ],
    },
)
