from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    config = value('config')
    params = yaml.safe_load(Path(config).read_text())['mujoco_interface']['ros__parameters']
    for key in ('mjcf', 'enable_viewer'):
        if value(key):
            params[key] = yaml.safe_load(value(key))
    if yaml.safe_load(value('enable_rl')):
        params.update(enable_rl=True, target=float(value('target')),
                      pitch_kp=0., pitch_ki=0., pitch_kd=0.,
                      base_offset=[0., 0., .12])
    clock = {'use_sim_time': yaml.safe_load(value('use_sim_time'))}
    description = ParameterValue(xacro.process_file(value('urdf')).toxml(), value_type=str)
    nodes = [
        Node(package='eflm_simulation', executable='mujoco_interface',
             parameters=[value('motor_config'), params, clock], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': description,
                                 'publish_frequency': float(params['joint_state_frequency'])}])]
    if yaml.safe_load(value('enable_rviz')):
        nodes.append(Node(package='rviz2', executable='rviz2', parameters=[clock],
                          arguments=['-d', value('rviz_config')]))
    return nodes


def generate_launch_description():
    desc = Path(get_package_share_directory('eflm_description'))
    cfg = Path(get_package_share_directory('eflm_simulation')) / 'config'
    defaults = dict(enable_rl='false', target='0.5', config=cfg / 'simulation.yaml', motor_config=cfg / 'ak60_6_v11_kv80.yaml',
                    urdf=desc / 'urdf/robot.urdf.xacro', rviz_config=desc / 'rviz/robot.rviz',
                    mjcf='', enable_viewer='', enable_rviz='true', use_sim_time='true')
    return LaunchDescription([DeclareLaunchArgument(k, default_value=str(v))
                              for k, v in defaults.items()] + [OpaqueFunction(function=start)])
