from glob import glob

from setuptools import find_packages, setup

package_name = 'mfja_yaskawa_pick_place'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Niel MBEDE',
    maintainer_email='ryan-niel.tayou-mbede@utoulouse.fr',
    description='Montrac cycle of the right Yaskawa HC10 (operator, table, Montrac station, '
                'table) through MoveIt, arm_controller and gripper_controller, with mock hardware '
                'and on the real arm; pick and place action for the orchestrator.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pick_place = mfja_yaskawa_pick_place.cycle:main',
            'pick_place_server = mfja_yaskawa_pick_place.server:main',
            'teach = mfja_yaskawa_pick_place.teach:main',
        ],
    },
)
