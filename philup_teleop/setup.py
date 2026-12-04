from setuptools import find_packages, setup

package_name = 'philup_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
	('share/' + package_name + '/launch', ['launch/bringup.launch.py']),
('share/' + package_name + '/urdf',   ['urdf/PhilBot.urdf']),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='philup',
    maintainer_email='philup@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		'driver_node = philup_teleop.driver_node:main',
        ],
    },
)
