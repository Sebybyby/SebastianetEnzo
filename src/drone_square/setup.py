from setuptools import find_packages, setup

package_name = 'drone_square'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/square_with_pylons.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='seatech',
    maintainer_email='tatayoyoh@mymail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'square_flight = drone_square.square_flight:main',
            'red_stop = drone_square.red_stop:main',
            'orange_mission = drone_square.orange_mission:main',
            'box_spawner = drone_square.box_spawner:main',
            'wait_for_space = drone_square.wait_for_space:main',
            'pylon_spawner = drone_square.pylon_spawner:main',
        ],
    },
)
