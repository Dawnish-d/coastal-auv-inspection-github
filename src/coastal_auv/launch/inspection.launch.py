import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetRemap


def generate_launch_description():
    share = get_package_share_directory('coastal_auv')
    os.environ['IGN_GAZEBO_RESOURCE_PATH'] = share + ':' + os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    full = LaunchConfiguration('full')
    nodes = [DeclareLaunchArgument('full', default_value='false'), DeclareLaunchArgument('world', default_value='coastal.sdf')]
    nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(get_package_share_directory('ros_gz_sim')+'/launch/gz_sim.launch.py'), launch_arguments={'gz_args':[share+'/worlds/', LaunchConfiguration('world'), ' -r --gui-config '+share+'/config/gui.config']}.items()))
    nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', parameters=[{'config_file':share+'/config/bridge.yaml'}]))
    nodes.append(Node(package='ros_gz_image', executable='image_bridge', arguments=['/auv/rgbd/image', '/auv/rgbd/depth_image']))
    nodes.append(Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--frame-id','base_link','--child-frame-id','base_scan']))
    nodes.append(Node(package='tf2_ros', executable='static_transform_publisher', arguments=['--frame-id','map','--child-frame-id','odom']))
    nodes.append(Node(package='coastal_auv', executable='controller', parameters=[{'use_sim_time':True}]))
    for executable in ['safety_map', 'perception', 'mission', 'panel']:
        nodes.append(Node(package='coastal_auv', executable=executable, parameters=[{'use_sim_time':True}], condition=IfCondition(full)))
    nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(get_package_share_directory('slam_toolbox')+'/launch/online_async_launch.py'), launch_arguments={'use_sim_time':'true','slam_params_file':share+'/config/slam.yaml'}.items(), condition=IfCondition(full)))
    nodes.append(GroupAction([SetRemap(src='/goal_pose', dst='/auv/nav2_direct_goal_disabled'), IncludeLaunchDescription(PythonLaunchDescriptionSource(get_package_share_directory('nav2_bringup')+'/launch/navigation_launch.py'), launch_arguments={'use_sim_time':'true','use_composition':'False','params_file':share+'/config/nav2.yaml'}.items())], condition=IfCondition(full)))
    nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d',share+'/config/inspection.rviz'], parameters=[{'use_sim_time':True}], condition=IfCondition(full)))
    return LaunchDescription(nodes)
