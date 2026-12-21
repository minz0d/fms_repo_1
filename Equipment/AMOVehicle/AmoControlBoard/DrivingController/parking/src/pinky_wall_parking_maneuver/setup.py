from glob import glob

from setuptools import find_packages, setup

package_name = 'pinky_wall_parking_maneuver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sado',
    maintainer_email='52153542+solidSnakesado@users.noreply.github.com',
    description='Slot search and parallel parking (Reeds-Shepp, Hybrid A*)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'slot_parallel_node = pinky_wall_parking_maneuver.slot_parallel_node:main',
            'slot_parallel_eval = pinky_wall_parking_maneuver.slot_parallel_eval:main',
            'perp_park_node = pinky_wall_parking_maneuver.perp_park_node:main',
            'perp_search_node = pinky_wall_parking_maneuver.perp_search_node:main',
            'slot_search_node = pinky_wall_parking_maneuver.slot_search_node:main',
            'lot_drive_node = pinky_wall_parking_maneuver.lot_drive_node:main',
            'lot_arrow_node = pinky_wall_parking_maneuver.lot_arrow_node:main',
            'state_text_node = pinky_wall_parking_maneuver.state_text_node:main',
        ],
    },
)
