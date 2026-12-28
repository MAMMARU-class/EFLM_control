"""Replay saved poses with continuous translation in MuJoCo."""
import argparse
import time
from common import ROOT, model, mj, np


def load(m, name):
    directory = ROOT/'SLIP_base_traj'/name
    with np.load(directory/'common.npz') as data:
        t = data['Timing/time']
        q = np.zeros((len(t), m.nq))
        q[:,:2] = data['Body/position']
        stride = float(data['Metadata/stride_length'])
        duration = float(data['Metadata/cycle_duration'])
    for i,side in enumerate(('left','right')):
        j = 3+5*i
        prefix = side.capitalize()+'Leg/'
        for phase in ('stance','swing'):
            with np.load(directory/(side+'_'+phase+'.npz')) as leg:
                indices = leg['Timing/sample_index']
                q[indices,j:j+3] = leg[prefix+'Joint/position']
                q[indices,j+3] = leg[prefix+'Playback/pivot']
                q[indices,j+4] = leg[prefix+'Spring/displacement']+m.qpos_spring[j+4]
    return q, duration, stride


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed',type=float,default=1.)
    parser.add_argument('--headless',action='store_true')
    args = parser.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0:
        parser.error('speed must be positive')
    m = model()
    d = mj.MjData(m)
    initial, transition, _ = load(m,'startup')
    cycle, period, stride = load(m,'steady')
    dt = period/len(cycle)

    def display(t):
        if t < transition:
            d.qpos[:] = initial[min(int(t/dt),len(initial)-1)]
        else:
            count, phase = divmod(t-transition,period)
            d.qpos[:] = cycle[min(int(phase/dt),len(cycle)-1)]
            d.qpos[0] += count*stride
        d.time = t
        mj.mj_forward(m,d)

    if args.headless:
        error = 0.
        for t in np.arange(0,transition+3*period,dt):
            display(t)
            for side in ('left','right'):
                delta = d.site(side+'_D').xpos-d.site(side+'_spring_D').xpos
                error = max(error,np.linalg.norm(delta))
        print(f'Maximum closure error {error:.3g} m')
        if error > 1e-5:
            raise RuntimeError('Four-bar closure failed')
        return
    import mujoco.viewer as viewer
    display(0.)
    with viewer.launch_passive(m,d,show_left_ui=False,show_right_ui=False) as window:
        window.cam.distance = 1.1
        window.cam.azimuth = 90
        window.cam.elevation = -8
        start = time.monotonic()
        while window.is_running():
            with window.lock():
                display((time.monotonic()-start)*args.speed)
                window.cam.lookat[:] = [d.qpos[0],0,.16]
            window.sync()
            time.sleep(.005)


if __name__ == '__main__':
    main()
