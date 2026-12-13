"""Start the manual inspection simulator with optional RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def generate_launch_description():
    models = Path(get_package_share_directory('inspection_description')) / 'urdf'
    config = Path(get_package_share_directory('inspection_bringup')) / 'rviz' / 'tank.rviz'

    def publisher(name, topic):
        xml = xacro.process_file(str(models / (name + '.urdf.xacro'))).toxml()
        return Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name=name + '_state_publisher', remappings=[('robot_description', topic)],
            parameters=[{'robot_description': ParameterValue(xml, value_type=str)}])

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('noise', default_value='true'),
        DeclareLaunchArgument('slip', default_value='0.03'),
        publisher('tank', 'tank_description'),
        publisher('robot', 'robot_description'),
        Node(package='inspection_simulation', executable='surface_sim', output='screen',
             parameters=[{
                 'noise': ParameterValue(LaunchConfiguration('noise'), value_type=bool),
                 'slip': ParameterValue(LaunchConfiguration('slip'), value_type=float)}]),
        Node(package='inspection_simulation', executable='inspector', output='screen',
             parameters=[{'gui': ParameterValue(LaunchConfiguration('gui'), value_type=bool)}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(config)],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
