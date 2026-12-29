"""Torque-space tracking QP and independent MuJoCo rollout."""
from common import ROOT, model, mj, np
from inverse_dynamics import dynamics
import argparse
from io import BytesIO
import json
import os
import shutil
import tempfile
import time
from zipfile import ZipFile, ZIP_DEFLATED

M = [3,4,8,9]
S = [7,12]
OUT = ROOT/'integrated'


def load(m, name):
    """Reconstruct the reference state from leg phase samples."""
    directory = ROOT/'SLIP_base_traj'/name
    with np.load(directory/'common.npz', allow_pickle=False) as data:
        n = len(data['Timing/time'])
        q = np.zeros((n, m.nq))
        q[:,:2] = data['Body/position']
        stride = float(data['Metadata/stride_length'])
        duration = float(data['Metadata/cycle_duration'])
    for i,side in enumerate(('left','right')):
        j = 3+5*i
        prefix = side.capitalize()+'Leg/'
        covered = np.zeros(n, dtype=bool)
        for phase in ('stance','swing'):
            with np.load(directory/(side+'_'+phase+'.npz'), allow_pickle=False) as leg:
                idx = leg['Timing/sample_index']
                if np.any(covered[idx]):
                    raise ValueError(f'{side}: duplicate phase samples')
                covered[idx] = True
                q[idx,j:j+3] = leg[prefix+'Joint/position']
                q[idx,j+3] = leg[prefix+'Playback/pivot']
                q[idx,j+4] = leg[prefix+'Spring/displacement']+m.qpos_spring[j+4]
        if not covered.all():
            raise ValueError(f'{side}: missing phase samples')
    return q, duration, stride


def reference(m, cycles):
    parts = []
    for name in ('startup','steady'):
        q, duration, stride = load(m,name)
        folder = ROOT/'SLIP_base_traj'/name
        with np.load(folder/'common.npz') as c:
            contact = c['Timing/contact_schedule'].astype(bool)
            com = c['CoM/position']
        ff = np.zeros((2,len(q),4))
        feet = np.empty((len(q),2,2))
        # Unloaded inverse dynamics along the SLIP foot IK, before stance blending.
        # Wrap the steady cycle so its derivatives are periodic.
        if name == 'steady':
            shift = np.zeros(m.nq)
            shift[0] = stride
            padded = np.vstack((q[-2:]-shift,q,q[:2]+shift))
        else:
            padded = np.vstack((q,load(m,'steady')[0][:2]))
        unloaded = dynamics(m,mj.MjData(m),padded,np.zeros((len(padded),2),bool),
                            padded[:,S]-m.qpos_spring[S],0.)[2]
        swing = unloaded[2:-2] if name == 'steady' else unloaded[:-2]
        for phase, label in enumerate(('swing','stance')):
            for i,side in enumerate(('left','right')):
                with np.load(folder/f'{side}_{label}.npz') as leg:
                    idx = leg['Timing/sample_index']
                    prefix = side.capitalize()+'Leg/'
                    ff[phase,idx,2*i:2*i+2] = (swing[idx,i] if phase == 0 else leg[prefix+'Motor/torque'])
                    feet[idx,i] = leg[prefix+'Foot/position']
        for k in range(cycles if name=='steady' else 1):
            pose = q.copy()
            pose[:,0] += k*stride
            parts.append((pose,ff.sum(axis=0),contact,com+[k*stride,0],feet+[k*stride,0]))
    return [np.concatenate(x) for x in zip(*parts)]


def limits(v):
    rpm = v*(30/np.pi)
    return -np.clip((285+rpm)*(9/130),0,9),np.clip((285-rpm)*(9/130),0,9)


def step_physics(m, d, cmd, integral):
    integral -= d.qpos[2]*m.opt.timestep
    d.qfrc_applied[2] = -1500*d.qpos[2]+3000*integral-6*d.qvel[2]
    for j in S:
        ds = d.qpos[j]-m.qpos_spring[j]
        u = min(max(ds/.00005,0.),1.)
        d.qfrc_applied[j] = -5e4*(max(ds-.012,0.)**1.2-max(-ds,0.)**1.2)-3.4*u*u*(3-2*u)
    d.ctrl[:] = np.clip(cmd,*limits(d.qvel[M]))
    mj.mj_step(m,d)
    return integral


def motor_samples(previous, command, hold):
    for sub in range(4):
        yield command if hold else previous+(command-previous)*((sub+1)/4)


def rollout(m,q,v,ff,contact,targets,commands=None,viewer=None,d=None,hold=False,record=True):
    if d is None:
        d = mj.MjData(m)
    mj.mj_resetData(m,d)
    d.qpos[:] = q[0]
    d.qvel[:] = v[0]
    integral = 0.
    prev = np.zeros(4)
    log = []
    forces = []
    applied = []
    support = []
    start = time.monotonic()
    for i,target in enumerate(q):
        mj.mj_forward(m,d)
        if commands is None:
            err = target[M]-d.qpos[M]
            speed = d.qvel[0]-v[i,0]
            err[::2] -= .07*speed + 1.8*(d.qpos[0]-target[0]-.07*v[i,0])
            nominal = ff[i]+65*err+.8*(v[i,M]-d.qvel[M])
            for leg, side in enumerate(("left","right")):
                jac = np.empty((3,m.nv))
                site = d.site(side+"_Y")
                mj.mj_jacSite(m,d,jac,None,site.id)
                pair = slice(2*leg,2*leg+2)
                foot_error = targets[i,leg]-site.xpos[[0,2]]+d.qpos[:2]-target[:2]
                nominal[pair] += jac[[0,2]][:,M[pair]].T @ (25*foot_error)
            nominal[[0,2]] -= 2.0*d.qfrc_applied[2]/2
            lo,hi = limits(d.qvel[M])
            # Exact box QP: ||tau-nominal||² + w ||tau-prev||².
            cmd = np.clip(np.clip((nominal+.35*prev)/1.35,prev-1.5,prev+1.5),lo,hi)
        else:
            cmd = commands[i]
        if record:
            feet = np.array([d.site(s+'_Y').xpos[[0,2]] for s in ('left','right')])
            log.append((d.qpos.copy(),d.qvel.copy(),cmd.copy(),d.subtree_com[1,[0,2]],feet))
        for commanded in motor_samples(prev, cmd, hold):
            integral = step_physics(m,d,commanded,integral)
            if record:
                applied.append(d.ctrl.copy())
                support.append(d.qfrc_applied[2])
                grf = np.zeros((2,2))
                for k in range(d.ncon):
                    c = d.contact[k]
                    wrench = np.empty(6)
                    mj.mj_contactForce(m,d,k,wrench)
                    world = c.frame.reshape(3,3).T @ wrench[:3]
                    name = m.geom(c.geom2).name
                    grf[int('right' in name)] += world[[0,2]]
                forces.append(grf)
        prev = cmd
        if viewer and (i+1)%8==0:
            viewer.cam.lookat[:] = [d.qpos[0],0,.16]
            viewer.sync()
            time.sleep(max(0,start+d.time-time.monotonic()))
    if not record:
        return None
    return [np.array(x) for x in zip(*log)] + [np.array(applied),np.array(forces),np.array(support)]


def generate(m, cycles, hold, path):
    q,ff,contact,com,feet = reference(m,cycles)
    v = np.gradient(q,.002,axis=0)
    pos,vel,cmd,actual,toes,applied,grf,support = rollout(m,q,v,ff,contact,feet,hold=hold)
    # Store the bounded QP output for each leg and phase, not the unbounded feedforward.
    startup_count = len(load(m, 'startup')[0])
    steady_count = len(load(m, 'steady')[0])
    for name, offset, count in (('startup', 0, startup_count),
                                ('steady', startup_count, steady_count)):
        torque = cmd[offset:offset+count]
        phase_contact = contact[offset:offset+count]
        for label, mask in (('stance', phase_contact), ('swing', ~phase_contact)):
            phase_torque = np.zeros_like(torque)
            for leg in range(2):
                phase_torque[mask[:, leg], 2*leg:2*leg+2] = torque[mask[:, leg], 2*leg:2*leg+2]
            np.save(OUT/f'{name}_{label}.npy', phase_torque)
    print('rms',np.mean((com-actual)**2,axis=0)**.5,'toe',np.mean((feet-toes)**2)**.5)
    print('peak torque, delta, friction excess, min height',abs(applied).max(),
          abs(np.diff(cmd,axis=0)).max(),(abs(grf[:,:,0])-.4*grf[:,:,1]).max(),pos[:,1].min())
    print('support RMS/peak',np.mean(support**2)**.5,abs(support).max())
    print('swing RMS',np.mean((feet-toes)[~contact]**2)**.5,'flight samples',np.sum(grf[:,:,1].sum(axis=1)<1))
    np.savez_compressed(path,qpos=pos,qvel=vel,command=cmd,com=actual,feet=toes,
                        ref_com=com,ref_feet=feet,ref_contact=contact,applied=applied,grf=grf,support_torque=support,
                        time=np.arange(len(q))*.002,physics_time=np.arange(len(grf))*.0005)
    return pos,vel,cmd


def package_trajectory(m, commands):
    """Publish bounded QP commands in the phase files of both reference ZIPs."""
    source = ROOT/'SLIP_base_traj'
    local_zip = ROOT/'SLIP_base_traj.zip'
    ros_zip = ROOT.parents[1]/'src/reference/SLIP_base_traj.zip'
    manifest = json.loads((source/'manifest.json').read_text())
    manifest['motor_torque_source'] = 'TN-bounded integrated QP command at 500 Hz'

    start_count = len(load(m, 'startup')[0])
    steady_count = len(load(m, 'steady')[0])
    if len(commands) < start_count+steady_count:
        raise ValueError('at least one steady cycle is required to package the trajectory')

    with tempfile.NamedTemporaryFile(dir=ROOT, suffix='.zip', delete=False) as temporary:
        temporary_path = temporary.name
    try:
        with ZipFile(temporary_path, 'w', compression=ZIP_DEFLATED) as archive:
            for path in sorted(source.rglob('*')):
                if not path.is_file():
                    continue
                relative = path.relative_to(source)
                member = 'SLIP_base_traj/'+relative.as_posix()
                if path.name == 'manifest.json':
                    content = (json.dumps(manifest, indent=2, ensure_ascii=False)+'\n').encode()
                elif path.suffix == '.npz' and path.stem in (
                        'left_stance', 'left_swing', 'right_stance', 'right_swing'):
                    segment, filename = relative.parts
                    offset = 0 if segment == 'startup' else start_count
                    leg = 0 if filename.startswith('left_') else 1
                    key = ('LeftLeg/' if leg == 0 else 'RightLeg/')+'Motor/torque'
                    with np.load(path, allow_pickle=False) as original:
                        fields = {name: original[name] for name in original.files}
                    indices = fields['Timing/sample_index']
                    fields[key] = commands[offset+indices, 2*leg:2*leg+2].copy()
                    buffer = BytesIO()
                    np.savez_compressed(buffer, **fields)
                    content = buffer.getvalue()
                else:
                    content = path.read_bytes()
                archive.writestr(member, content)
        os.replace(temporary_path, local_zip)
    finally:
        if os.path.exists(temporary_path):
            os.unlink(temporary_path)

    ros_zip.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=ros_zip.parent, suffix='.zip', delete=False) as temporary:
        ros_temporary = temporary.name
    try:
        shutil.copyfile(local_zip, ros_temporary)
        os.replace(ros_temporary, ros_zip)
    finally:
        if os.path.exists(ros_temporary):
            os.unlink(ros_temporary)
    print('Updated reference ZIPs:', local_zip, ros_zip)


if __name__=='__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--cycles',type=int,default=3)
    p.add_argument('mode',nargs='?',default='generate',choices=['generate','play','physics','graph','check'])
    p.add_argument("--hold",action="store_true",help="ROS2 zero-order hold")
    args = p.parse_args()
    OUT.mkdir(exist_ok=True)
    m = model()
    m.dof_damping[M] = .03
    path = OUT/('hold.npz' if args.hold else 'motion.npz')
    if args.mode in ('play', 'graph'):
        from visualize import play, graph
        (play if args.mode == 'play' else graph)(args.hold)
        raise SystemExit
    if args.mode == 'physics':
        # One left/right cycle contains two steps. Generate the entire twenty-step
        # command sequence before opening the viewer.
        physics_path = OUT/('physics_hold_20steps.npz' if args.hold else 'physics_20steps.npz')
        q,v,cmd = generate(m,10,args.hold,physics_path)
        import mujoco.viewer as viewer
        d = mj.MjData(m)
        with viewer.launch_passive(m,d,show_left_ui=False,show_right_ui=False) as window:
            window.cam.distance = 1.1
            window.cam.azimuth = 90
            window.cam.elevation = -8
            repetition = 0
            while window.is_running():
                repetition += 1
                print(f'Physics replay {repetition}, restarting from initial state',flush=True)
                rollout(m,q,v,None,None,None,cmd,window,d,args.hold,record=False)
        raise SystemExit
    if args.mode == 'check':
        with np.load(path) as saved:
            q,v,cmd = (saved[key] for key in ('qpos','qvel','command'))
        replay = rollout(m,q,v,None,None,None,cmd,hold=args.hold)[0]
        print('max qpos difference',np.max(abs(replay-q)))
        np.testing.assert_allclose(replay,q,atol=1e-9)
        raise SystemExit
    _, _, commands = generate(m,args.cycles,args.hold,path)
    package_trajectory(m, commands)
