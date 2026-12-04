from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os

URDF = os.path.expanduser('~/ros2_ws/src/philup_teleop/urdf/PhilBot.urdf')
SLAM_PARAMS = os.path.expanduser('~/ros2_ws/src/philup_teleop/config/mapper_params_online_async.yaml')

def generate_launch_description():
    return LaunchDescription([

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': open(URDF).read()}]
        ),

        Node(
            package='philup_teleop',
            executable='driver_node',
        ),

        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            parameters=[{
        	'serial_port': '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0',
	        'serial_baudrate': 115200,
                'frame_id': 'lidar_link',
            }],
        ),

#        ExecuteProcess(
#            cmd=['bash', '-c', 'sleep 10 && ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file ' + SLAM_PARAMS + ' -p use_sim_time:=false'],
#            output='screen',
#        ),

    ])
