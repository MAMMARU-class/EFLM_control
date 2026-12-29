from pathlib import Path
import sys
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

root = Path(__file__).resolve().parents[1]
folder = root/'src/reference'
planner_folder = root/'src/motion_planner'
sys.path.insert(0,str(planner_folder))
from trajectory import read_plan, initial


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    cycles = int(arg('cycles'))
    if cycles < 0 or arg('mode') not in ('direct','position_pd','qp'):
        raise ValueError('cycles >= 0 and mode direct, position_pd or qp required')
    plan = read_plan(arg('reference'),max(1,cycles))
    q,v = initial(plan)
    cfg = root/'src/eflm_simulation/config'
    params = yaml.safe_load((cfg/'simulation.yaml').read_text())['mujoco_interface']['ros__parameters']
    params.update(reference_sync=True,reference_samples=len(plan['tau']) if cycles else 0,reference_q=q,
                  reference_v=v,enable_viewer=arg('viewer').lower()=='true')
    nodes = []
    if arg('motion_planner').lower() == 'true':
        nodes.append(Node(package='motion_planner', executable='motion_planner',
                          parameters=[{'reference': arg('reference'),
                                       'mpc': arg('mpc').lower() == 'true',
                                       'mpc_hz': float(arg('mpc_hz'))}],
                          output='screen', on_exit=Shutdown()))
    if arg('whole_body_controller').lower() == 'true':
        nodes.append(Node(package='whole_body_controller', executable='whole_body_controller',
                          parameters=[{'mode': arg('mode')}], output='screen', on_exit=Shutdown()))
    nodes.append(Node(package='eflm_simulation',executable='mujoco_interface',
                      parameters=[str(cfg/'ak60_6_v11_kv80.yaml'),params],output='screen',
                      on_exit=Shutdown()))
    return nodes


def generate_launch_description():
    options = dict(reference=str(folder/'SLIP_base_traj.zip'),cycles='0',mode='direct',viewer='true', mpc='false', mpc_hz='50.0',
                   motion_planner='true',whole_body_controller='true')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in options.items()]+[OpaqueFunction(function=start)])
