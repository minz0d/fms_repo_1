from glob import glob

from setuptools import find_packages, setup

package_name = 'pinky_wall_parking_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='solidSnakesado',
    maintainer_email='52153542+solidSnakesado@users.noreply.github.com',
    description='Wall slot parking world for Pinky MuJoCo sim',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'scan_realism_node = pinky_wall_parking_sim.scan_realism_node:main',
            'drive_lag_node = pinky_wall_parking_sim.drive_lag_node:main',
            'parked_tf_node = pinky_wall_parking_sim.parked_tf_node:main',
        ],
    },
)
