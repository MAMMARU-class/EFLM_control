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
        # Publish consecutive startup steps once, then loop the steady steps.
        self.boundaries = []
        for offset, part in ((0, self.startup), (self.startup_size, self.steady)):
            contact = part['contact'].astype(bool)
            landings = np.flatnonzero(np.any(contact[1:] & ~contact[:-1], axis=1)) + 1
            self.boundaries.extend([offset, *(offset + landings)])
        self.boundaries.append(self.startup_size + self.period)
        self.end_sample = 0
        self.pub = node.create_publisher(UInt8MultiArray,'motion_plan',qos)
        self.publish(0)
        node.create_subscription(Float64MultiArray,'ground_truth/control_state',self.update,1)

    def publish(self, start):
        cycle, local = divmod(start-self.startup_size, self.period)
        if start < self.startup_size:
            cycle, local = -1, start
            source = self.startup
            index = local
        else:
            if self.cycles and cycle >= self.cycles:
                return
            source = self.steady
            index = self.startup_size + local
        stop = self.boundaries[np.searchsorted(self.boundaries, index, side='right')]
        self.end_sample = start + stop - index
        plan = {key: value[local:local+stop-index] for key,value in source.items()}
        if cycle > 0:
            for key in ('body','com','foot'):
                plan[key] = plan[key]+[cycle*self.stride,0]
        plan['_start_sample'] = np.array(start)
        buffer = BytesIO()
        np.savez_compressed(buffer,**plan)
        message = UInt8MultiArray()
        message.data = array('B',buffer.getvalue())
        self.pub.publish(message)
        print('plan', 'startup' if cycle < 0 else f'steady cycle {cycle+1}',
              'start',start,flush=True)

    def update(self,msg):
        sample = round(msg.data[0]*500)
        if sample == self.end_sample:
            self.publish(sample)
        current = next_phase(self.phase,np.asarray(msg.data)[[27,30]])
        if current != self.phase:
            self.phase = current
            print(f'{msg.data[0]:.3f} {current}')


if __name__ == '__main__':
    run('motion_planner', lambda node: MotionPlanner(node, sys.argv[1], int(sys.argv[2])))
