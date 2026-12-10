from glob import glob

from setuptools import find_packages, setup

package_name = 'pge_hmi'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/web', glob('web/*.html')),
        ('share/' + package_name + '/web/css', glob('web/css/*.css')),
        ('share/' + package_name + '/web/js', glob('web/js/*.js')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Niel MBEDE',
    maintainer_email='ryan-niel.tayou-mbede@utoulouse.fr',
    description='HMI of the PGE cell: web page and bridge node to the orchestrator only.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hmi_bridge = pge_hmi.bridge_node:main',
        ],
    },
)
