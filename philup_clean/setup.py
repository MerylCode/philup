from setuptools import find_packages, setup

package_name = 'philup_clean'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/nav.launch.py']),
        ('share/' + package_name + '/config', ['config/amcl_params.yaml']),
        ('share/' + package_name + '/config', ['config/nav2_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='philup',
    maintainer_email='philup@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'yeehaw_node = philup_clean.yeehaw:main',
            'philup_follower = philup_clean.philup_follower:main',
            'coverage_planner = philup_clean.coverage_planner:main',
            'led_test = philup_clean.led_test:main',
            'eyes_node = philup_clean.eyes_node:main',
            'record_ramp = philup_clean.record_ramp:main',
            'waypoint_adapter = philup_clean.waypoint_adapter:main',
            'servo_close = philup_clean.servo_close:main',
        ],
    },
)
