import copy
from launch import LaunchDescription
import launch_ros.actions
from launch.actions import IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, ThisLaunchFileDir
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import sys
import pathlib
import os
import yaml
sys.path.append(str(pathlib.Path(__file__).parent.absolute()))

def generate_launch_description():

    return LaunchDescription([

        launch_ros.actions.Node(
            package='optitrack_listener2',
            executable='mocap2_driver',
            name='mocap2_driver',
            output='screen',
            parameters=[
                {   
                    'connection_type': "Unicast", # Unicast / Multicast
                    'server_address': "192.168.1.2",
                    'local_address': "192.168.1.60",
                    'multicast_address': "239.255.42.99",
                    'server_command_port': 1510,
                    'server_data_port': 1511,

                    'rigid_body_stream_id': 0,
                    
                    'odom_frame_id': "optitrack_link",
                    'map_frame_id': "optitrack_odom",
                    'publish_tf': False,

                    'publish_pose': True, # True: PoseStamped su /optitrack/pose (sul drone pose_to_odom la riconverte), False: Odometry su /optitrack/odometry
                    'publish_rate': 50.0, # Hz, 0 = ogni frame OptiTrack
                }
            ]
        )

    ])