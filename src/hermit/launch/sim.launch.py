import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.substitutions import Command
import yaml

def generate_launch_description():

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # urdf_file_name = 'urdf/hermit.urdf.xml'
    urdf_file_name = 'urdf/hermit.urdf.xacro'
    urdf = os.path.join(
        get_package_share_directory('hermit'),
        urdf_file_name)
        
    rviz_config_file = os.path.join(get_package_share_directory('hermit'), 'urdf/hermit.rviz')
    
    param_path = os.path.join(get_package_share_directory('hermit'), 'urdf/params.yaml')
    with open(param_path, 'r') as file:
        data = yaml.safe_load(file)

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            # output='screen',
            parameters=[{'random': True, 
                                    'use_sim_time': use_sim_time, 
                                   'robot_description': Command(["xacro ", urdf, 
                                        " base_radius:=", str(data['ik_node']['ros__parameters']["base_radius"]), 
                                        " coxa_len:=", str(data['ik_node']['ros__parameters']["coxa_len"]), 
                                        " femur_len:=", str(data['ik_node']['ros__parameters']["femur_len"]), 
                                        " shin_len:=", str(data['ik_node']['ros__parameters']["shin_len"])
                                        ])}],
            arguments=[urdf]),
        # Node(
        #     package="joint_state_publisher_gui",
        #     executable="joint_state_publisher_gui",
        #     name="joint_state_publisher_gui",
        #     parameters=[{"use_gui": True}],
        # ),
        # Node(
        #     package='rviz2',
        #     executable='rviz2',
        #     name='rviz2',
        #     # output='screen',
        #     parameters=[{'use_sim_time': use_sim_time}],
        #     arguments=['-d', rviz_config_file]
        # ),
        Node(
            package='hermit',
            executable='ik_node', 
            name='ik_node',
            output='screen', 
            parameters=[param_path]
        ), 
        Node(
            package='hermit',
            executable='trajectory_node', 
            name='trajectory_node',
            output='screen', 
            parameters=[data['ik_node']['ros__parameters']]
        ), 
    ])
