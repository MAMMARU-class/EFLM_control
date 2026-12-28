import sys
from io import BytesIO
import numpy as np
from std_msgs.msg import Float64MultiArray, UInt8MultiArray
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from eflm_control_common.shared import run, qos, next_phase
from array import array
from zipfile import ZipFile
from trajectory import read_plan


class MotionPlanner:
    def __init__(self,node,path,cycles):
        self.node = node
        self.phase = ''
        self.cycles = cycles
        plan = read_plan(path,1)
        with ZipFile(path) as archive:
            with np.load(BytesIO(archive.read('SLIP_base_traj/startup/common.npz'))) as data:
                self.startup_size = len(data['Timing/time'])
            with np.load(BytesIO(archive.read('SLIP_base_traj/steady/common.npz'))) as data:
                self.stride = float(data['Metadata/stride_length'])
        self.startup = {key:value[:self.startup_size] for key,value in plan.items()}
        self.steady = {key:value[self.startup_size:] for key,value in plan.items()}
        self.period = len(self.steady['tau'])
        self.segment = -1
        self.pub = node.create_publisher(UInt8MultiArray,'motion_plan',qos)
        self.publish()
        node.create_subscription(Float64MultiArray,'ground_truth/control_state',self.update,1)

    def publish(self):
        start = 0 if self.segment < 0 else self.startup_size+self.segment*self.period
        plan = dict(self.startup if self.segment < 0 else self.steady)
        if self.segment >= 0:
            for key in ('body','com','foot'):
                plan[key] = plan[key]+[self.segment*self.stride,0]
        plan['_start_sample'] = np.array(start)
        buffer = BytesIO()
        np.savez_compressed(buffer,**plan)
        message = UInt8MultiArray()
        message.data = array('B',buffer.getvalue())
        self.pub.publish(message)
        print('plan', 'startup' if self.segment < 0 else f'steady cycle {self.segment+1}',
              'start',start,flush=True)

    def update(self,msg):
        sample = round(msg.data[0]*500)
        segment = -1 if sample < self.startup_size else (sample-self.startup_size)//self.period
        if segment != self.segment and (not self.cycles or segment < self.cycles):
            self.segment = segment
            self.publish()
        current = next_phase(self.phase,np.asarray(msg.data)[[27,30]])
        if current != self.phase:
            self.phase = current
            print(f'{msg.data[0]:.3f} {current}')


if __name__ == '__main__':
    run('motion_planner', lambda node: MotionPlanner(node, sys.argv[1], int(sys.argv[2])))
