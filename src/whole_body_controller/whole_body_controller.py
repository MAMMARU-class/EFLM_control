import sys
from io import BytesIO
import numpy as np
from std_msgs.msg import Float64MultiArray, UInt8MultiArray
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from eflm_control_common.shared import run, qos, next_phase
from collections import deque
from pathlib import Path
from std_msgs.msg import MultiArrayDimension

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'.control_deps'))
import mujoco as mj
from tracking_modes import command

motors = [3,4,8,9]


class Controller:
    def __init__(self,node,mode):
        if mode not in ('direct', 'position_pd', 'wbc'):
            raise ValueError(f'unknown tracking mode: {mode}')
        self.mode = mode
        self.plan = None
        self.last = 0
        self.errors = deque(maxlen=500)
        self.start_sample = 0
        self.pending = None
        self.last_command = None
        self.phase = ''
        self.m = mj.MjModel.from_xml_path(str(ROOT/'src/eflm_description/mjcf/scene.xml'))
        self.m.dof_armature[motors] = .00002435*36
        self.m.dof_damping[motors] = .03
        self.d = mj.MjData(self.m)
        mj.mj_setConst(self.m,self.d)
        self.pub = node.create_publisher(Float64MultiArray,'motor_commands',1)
        node.create_subscription(UInt8MultiArray,'motion_plan',self.receive,qos)
        node.create_subscription(Float64MultiArray,'ground_truth/control_state',self.update,1)

    def receive(self,msg):
        with np.load(BytesIO(bytes(msg.data))) as data:
            plan = dict(data)
        self.start_sample = int(plan.pop("_start_sample"))
        self.plan = plan
        print('plan samples',len(self.plan['tau']),'start',self.start_sample)
        if self.pending is not None:
            self.update(self.pending)

    def update(self,msg):
        seq = int(msg.layout.dim[0].label)
        if seq == self.last and self.last_command is not None:
            self.pub.publish(self.last_command)
            return
        if seq < self.last:
            return
        self.pending = msg
        if self.plan is None or not self.pub.get_subscription_count():
            return
        x = np.asarray(msg.data)
        i = round(x[0]*500)
        if i != self.last or seq != i+1:
            raise ValueError('simulation clock discontinuity')
        local = i-self.start_sample
        if local < 0 or local >= len(self.plan['tau']):
            return
        ref = {k:v[local] for k,v in self.plan.items()}
        m,d = self.m,self.d
        d.qpos[:] = x[1:14]
        d.qvel[:] = x[14:27]
        mj.mj_forward(m,d)
        contact = x[[27,30]].astype(bool)
        self.phase = next_phase(self.phase,contact)
        force = x[[28,29,31,32]]
        com = d.subtree_com[1,[0,2]]
        if self.mode == 'wbc':
            from wbc import solve
            tau = solve(m,d,ref,contact,x[-1])
        else:
            tau = command(self.mode,ref,d.qpos,d.qvel)
        self.errors.append(np.r_[d.qpos[motors]-ref['q'][:,:2].ravel(),com-ref['com'],
                                 force-ref['force'].ravel(),contact!=ref['contact'],tau-ref['tau'].ravel()])
        self.last = seq
        if seq%500==0:
            rms = np.sqrt(np.mean(np.square(self.errors),axis=0))
            print(seq,self.phase,'RMS joint(rad), CoM(m), GRF(N), phase mismatch fraction, command error(Nm)',
                  rms[:4].round(4),rms[4:6].round(4),rms[6:10].round(3),
                  np.mean(np.asarray(self.errors)[:,10:12],axis=0).round(3),rms[12:].round(4))
        out = Float64MultiArray()
        out.layout.dim = [MultiArrayDimension(label=str(seq),size=4,stride=4)]
        out.data = tau.tolist()
        self.last_command = out
        self.pending = None
        self.pub.publish(out)


if __name__ == '__main__':
    run('whole_body_controller', lambda node: Controller(node, sys.argv[1]))
