"""Standalone MuJoCo simulation. Torque commands are joint-side Nm."""
import argparse
from pathlib import Path
import time

import mujoco
import numpy as np


class Simulator:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name('scene.xml')))
        self.data = mujoco.MjData(self.model)
        self.motor_dofs = self.model.jnt_dofadr[self.model.actuator_trnid[:, 0]]
        self.spring_joints = [self.model.joint(side+'_spring_extension')
                              for side in ('left', 'right')]
        self.reset()

    def reset(self):
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.model.key('initial').id)
        mujoco.mj_forward(self.model, self.data)

    def step(self, torque_nm):
        """Advance one 0.125 ms physics step with four requested motor torques."""
        torque = np.asarray(torque_nm, dtype=float)
        if torque.shape != (4,) or not np.isfinite(torque).all():
            raise ValueError('Expected four finite torques: left hip/knee, right hip/knee')
        rpm = self.data.qvel[self.motor_dofs]*30/np.pi
        upper = np.clip(np.where(rpm <= 155., 9., .0692308*(285.-rpm)), -9., 9.)
        lower = -np.clip(np.where(-rpm <= 155., 9., .0692308*(285.+rpm)), -9., 9.)
        upper = np.where(rpm >= 415., -9., upper)
        lower = np.where(rpm <= -415., 9., lower)
        self.data.ctrl[:] = np.clip(torque, lower, upper)
        for joint in self.spring_joints:
            ds = self.data.qpos[joint.qposadr[0]]-self.model.qpos_spring[joint.qposadr[0]]
            length = .075+ds
            u = np.clip(ds/.00005, 0., 1.)
            stop = 5e4*(max(length-.087, 0.)**1.2-max(.075-length, 0.)**1.2)
            self.data.qfrc_applied[joint.dofadr[0]] = -stop-3.4*u*u*(3.-2.*u)
        mujoco.mj_step(self.model, self.data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=5.)
    args = parser.parse_args()
    if not 0 < args.seconds < float('inf'):
        parser.error('--seconds must be finite and positive')
    sim = Simulator()
    if args.headless:
        while sim.data.time < args.seconds:
            sim.step(np.zeros(4))
        print(f'Simulated {sim.data.time:.3f} s')
    else:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
            viewer.cam.distance = 1.2
            viewer.cam.azimuth = 90
            viewer.cam.elevation = -10
            while viewer.is_running() and sim.data.time < args.seconds:
                started = time.perf_counter()
                for _ in range(80):
                    sim.step(np.zeros(4))
                viewer.cam.lookat[:] = sim.data.body('body').xpos
                viewer.sync()
                time.sleep(max(0., .01-(time.perf_counter()-started)))


if __name__ == '__main__':
    main()
