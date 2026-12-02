"""Nav2 consumes existing SLAM/feedback; it does not start another simulator."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    share=get_package_share_directory('unitree_go2_sim')
    config=os.path.join(share,'config/navigation.yaml')
    nodes=[SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE',os.path.join(share,'config/ros_services.xml'))),ExecuteProcess(cmd=['python3',str(Path.home()/'bin/navigation_cloud.py')],output='screen')]
    for package,executable,name in [
        ('nav2_planner','planner_server','planner_server'),
        ('nav2_controller','controller_server','controller_server'),
        ('nav2_collision_monitor','collision_monitor','collision_monitor'),
        ('nav2_bt_navigator','bt_navigator','bt_navigator')]:
        parameters=[config,{'use_sim_time':True}]
        if name=='bt_navigator':
            parameters.append({'default_nav_to_pose_bt_xml':os.path.join(share,'config/navigation_to_pose.xml')})
        nodes.append(Node(package=package,executable=executable,name=name,output='screen',
            parameters=parameters,remappings=[('cmd_vel','/navigation/cmd_vel_raw')]))
    nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
        name='navigation_lifecycle_manager',output='screen',parameters=[{
            'use_sim_time':True,'autostart':True,'bond_timeout':4.0,
            'node_names':['planner_server','controller_server','collision_monitor','bt_navigator']}]))
    return LaunchDescription(nodes)
