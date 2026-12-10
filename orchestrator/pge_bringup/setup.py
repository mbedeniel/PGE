from glob import glob

from setuptools import setup

package_name = 'pge_bringup'

setup(
    name=package_name,
    version='0.2.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Niel MBEDE',
    maintainer_email='ryan-niel.tayou-mbede@utoulouse.fr',
    description='The J1 cycle on the real cell (right HC10, right Montrac) in one launch.',
    license='Apache-2.0',
    tests_require=['pytest'],
)
