from pathlib import Path
import sys
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

weights = dict(height_weight='300000',
               fx_weight='1', fz_weight='1', impulse_weight='100',
               td_vz_weight='20000', td_z_weight='2000000')

root = Path(__file__).resolve().parents[1]
folder = root/'src/reference'
planner_folder = root/'src/motion_planner'
sys.path.insert(0,str(planner_folder))
from trajectory import read_plan, initial


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    mode = arg('mpc').lower()
    mode = {'true': 'tracking', 'false': 'off'}.get(mode, mode)
    if mode not in ('off', 'tracking', 'periodic'):
        raise ValueError('mpc must be off, tracking or periodic')
    wx = arg('position_weight')
    if wx == 'auto':
        wx = 8e7 if mode == 'periodic' else 3e5
    cycles = int(arg('cycles'))
    if cycles < 0 or arg('mode') not in ('direct','position_pd','qp'):
        raise ValueError('cycles >= 0 and mode direct, position_pd or qp required')
    motion, reference = arg('motion'), arg('reference')
    if motion and reference:
        raise ValueError('Specify only one of motion or reference')
    if not reference:
        motions = {p.stem: p for p in folder.glob('*.zip') if p.is_file()}
        key = (motion or 'SLIP_base_traj').removesuffix('.zip')
        if key not in motions:
            raise ValueError(f'Unknown motion {key!r}. Available: {", ".join(sorted(motions))}')
        reference = str(motions[key])
    print(f'Motion archive: {reference}', flush=True)
    plan = read_plan(reference, max(1, cycles))
    q,v = initial(plan)
    cfg = root/'src/eflm_simulation/config'
    params = yaml.safe_load((cfg/'simulation.yaml').read_text())['mujoco_interface']['ros__parameters']
    params.update(test_force_z=float(arg('test_force_z')), test_force_time=float(arg('test_force_time')))
    params.update(reference_sync=True,reference_samples=len(plan['tau']) if cycles else 0,reference_q=q,
                  reference_v=v,enable_viewer=arg('viewer').lower()=='true')
    nodes = []
    posture = arg('posture_weight')
    if posture == 'auto':
        posture = 0.45 if mode != 'off' else 0.0
    if arg('motion_planner').lower() == 'true':
        nodes.append(Node(package='motion_planner', executable='motion_planner',
                          parameters=[{'reference': reference,
                                       'mpc_mode': ParameterValue(mode, value_type=str),
                                       'mpc_hz': float(arg('mpc_hz')),
                                       'phase_window': int(arg('phase_window')),
                                       'position_weight': float(wx),
                                       **{k: float(arg(k)) for k in weights},
                                       'delay_samples': int(arg('delay_samples'))}],
                          output='screen', on_exit=Shutdown()))
    if arg('whole_body_controller').lower() == 'true':
        nodes.append(Node(package='whole_body_controller', executable='whole_body_controller',
                          parameters=[{'mode': arg('mode'),
                                       'posture_weight': float(posture)}], output='screen', on_exit=Shutdown()))
    nodes.append(Node(package='eflm_simulation',executable='mujoco_interface',
                      parameters=[str(cfg/'ak60_6_v11_kv80.yaml'),params],output='screen',
                      on_exit=Shutdown()))
    return nodes


def generate_launch_description():
    options = dict(motion='', reference='',cycles='0',mode='direct',viewer='true', mpc='off', mpc_hz='50.0', posture_weight='auto',
                   test_force_z='0', test_force_time='6.89', phase_window='0', position_weight='auto', **weights, delay_samples='4',
                   motion_planner='true',whole_body_controller='true')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in options.items()]+[OpaqueFunction(function=start)])
