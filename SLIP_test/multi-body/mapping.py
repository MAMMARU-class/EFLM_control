"""Closed-chain IK and inverse dynamics for sagittal EFLM reference motion."""
from common import ROOT, model, mj, np
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import nnls

DT = .002
SIDES = ('left', 'right')
PAD = .0125


def source():
    data = np.load(ROOT.parent/'output/trajectory.npz')
    t, state, feet, contact = (data[k].copy() for k in ('time','state','feet','contact'))
    # Cut halfway through flight before a left landing. Match across the cut
    # using two consecutive flights, so stance feet never drift during blending.
    land = np.where(np.diff(contact[:,0].astype(int)) == 1)[0]+1
    leave = np.where(np.diff(contact[:,1].astype(int)) == -1)[0]+1
    cuts = [(i+leave[leave<i][-1])//2 for i in land if i < len(t)-60]
    start, end = cuts[13:15]
    stride = state[end,0]-state[start,0]
    width = 18
    sl = slice(end-width,end+width+1)
    prev = slice(start-width,start+width+1)
    assert not contact[sl].any() and not contact[prev].any()
    # Blend to a shared mid-flight trajectory with a flat central interval.
    u = np.clip((width-np.abs(np.arange(-width,width+1)))/(width-5),0,1)
    w = u**3*(10-15*u+6*u*u)
    com = state[:,:2].copy()
    for values in (com,feet):
        delta = values[sl]-[stride,0.]-values[prev]
        correction = .5*w.reshape((-1,)+(1,)*(values.ndim-1))*delta
        values[prev] += correction
        values[sl] -= correction
    feet[:,:,1] += PAD
    return com[:end+width], feet[:end+width], contact[:end+width], start, end, stride


def geometry(knee, ds):
    # Complex plane x - i*z, with thigh on the positive real axis.
    c = .13+.14*np.exp(1j*knee)
    v = c-.107
    cosine = (abs(v)**2+.03**2-(.135+ds)**2)/(.06*abs(v))
    angle = np.angle(v)-np.arccos(np.clip(cosine,-1,1))
    toe = c+.08*np.exp(1j*angle)
    return toe, angle, np.angle(v-.03*np.exp(1j*angle))


def ik(hip, feet, ds, m):
    target = feet-hip[:,None,:]
    radius = np.linalg.norm(target,axis=2)
    lo, hi = np.deg2rad([16.,144.])
    low, high = np.full_like(ds,lo), np.full_like(ds,hi)
    for _ in range(30):
        knee = (low+high)/2
        longer = abs(geometry(knee,ds)[0]) > radius
        low = np.where(longer,knee,low)
        high = np.where(longer,high,knee)
    toe, angle, pivot = geometry(knee,ds)
    thigh = np.arctan2(-target[:,:,1],target[:,:,0])-np.angle(toe)
    q = np.zeros((len(ds),13))
    q[:,:2] = hip
    for i, j in enumerate((3,8)):
        q[:,j] = thigh[:,i]-np.deg2rad(65)
        q[:,j+1] = knee[:,i]-np.deg2rad(70)
        q[:,j+2] = angle[:,i]-knee[:,i]+np.deg2rad(70)
        quat = m.body(SIDES[i]+'_spring_upper').quat
        q[:,j+3] = pivot[:,i]-2*np.arctan2(quat[2],quat[0])
        q[:,j+4] = ds[:,i]+m.qpos_spring[j+4]
    return q


def kinematics(m,d,com,feet,ds):
    hip = com+[.002715,.031502]
    for _ in range(7):
        q = ik(hip,feet,ds,m)
        actual = np.empty_like(com)
        for n,row in enumerate(q):
            d.qpos[:] = row
            mj.mj_kinematics(m,d)
            mj.mj_comPos(m,d)
            actual[n] = d.subtree_com[1,[0,2]]
        hip += com-actual
    return q,actual


def diff(x):
    return np.gradient(x,DT,axis=0,edge_order=2)


def spring_force(ds,rate):
    u = np.clip(ds/.00005,0,1)
    return -17430*ds-rate-3.4*u*u*(3-2*u)


def dynamics(m,d,q,contact,ds,weight):
    # Project out both D closure reactions using virtual displacements.
    dq = diff(q)
    ddq = diff(dq)
    forces = np.zeros((len(q),2,2))
    motors = np.empty((len(q),2,2))
    residual = np.empty((len(q),5))
    foot = np.empty_like(forces)
    jac = np.empty((3,13))
    inertial = np.empty(13)
    ids = [[m.site(side+'_'+suffix).id for suffix in ('Y','D','spring_D')] for side in SIDES]
    rays = np.array([[.4,-.4],[1.,1.]])
    for n,row in enumerate(q):
        d.qpos[:],d.qvel[:] = row,dq[n]
        mj.mj_fwdPosition(m,d)
        mj.mj_fwdVelocity(m,d)
        mj.mj_mulM(m,d,inertial,ddq[n])
        required = inertial+d.qfrc_bias-d.qfrc_passive
        required[[7,12]] += 3.4*np.minimum(ds[n]/.00005,1)**2*(3-2*np.minimum(ds[n]/.00005,1))
        # Independent coordinates: base x,z,pitch and hip,knee,extension per leg.
        basis = np.eye(13)[:,[0,1,2,3,4,7,8,9,12]]
        force_map = np.zeros((13,2))
        for i,(toe,tip,spring) in enumerate(ids):
            foot[n,i] = d.site_xpos[toe,[0,2]]
            mj.mj_jacSite(m,d,jac,None,tip)
            closure = jac[[0,2]]
            mj.mj_jacSite(m,d,jac,None,spring)
            closure -= jac[[0,2]]
            dependent = [5+5*i,6+5*i]
            basis[dependent] = np.linalg.solve(closure[:,dependent],-closure@basis)
            if contact[n,i]:
                mj.mj_jacSite(m,d,jac,None,toe)
                force_map = jac[[0,2]].T.copy()
        load = basis.T@required
        J = basis.T@force_map
        if contact[n].any():
            # Nonnegative friction-cone rays give an exact two-variable convex QP.
            weights = np.array([1.,1.,weight])
            coeff,_ = nnls(weights[:,None]*(J[:3]@rays),weights*load[:3])
            f = rays@coeff
            forces[n,np.argmax(contact[n])] = f
            load -= J@f
        motors[n] = load[[3,4,6,7]].reshape(2,2)
        residual[n] = load[[0,1,2,5,8]]
    return foot, forces, motors, residual


def save(directory, q, com, foot, force, torque, ds, contact, residual, stride, start, end):
    directory.mkdir(parents=True,exist_ok=True)
    sl = slice(start,end)
    common = {'Timing/time':np.arange(end-start)*DT,
              'Timing/contact_schedule':contact[sl],
              'Metadata/target_velocity':stride/((end-start)*DT) if start else 1.,
              'Metadata/cycle_duration':(end-start)*DT,
              'Metadata/stride_length':stride,
              'Diagnostics/balance_residual':residual[sl]}
    for phase,flag in [('stance',True),('swing',False)]:
        durations = np.zeros((end-start,2))
        for i in range(2):
            mask = contact[:,i]==flag
            if start:
                # Include the preceding and following cycle for phases crossing the cut.
                mask = np.tile(mask[start:end],3)
            edges = np.flatnonzero(np.diff(np.r_[False,mask,False].astype(int)))
            for a,b in edges.reshape(-1,2):
                offset = end-start if start else 0
                durations[max(a-offset,0):max(b-offset,0),i] = (b-a)*DT
        common['Timing/'+phase+'_duration'] = durations

    def motion(fields,name,position):
        velocity = diff(position)
        for key,value in zip(('position','velocity','acceleration'),
                             (position,velocity,diff(velocity))):
            fields[name+'/'+key] = value[sl]
    motion(common,'Body',q[:,:2])
    motion(common,'CoM',com)
    np.savez_compressed(directory/'common.npz',**common)
    for i,side in enumerate(SIDES):
        prefix = side.capitalize()+'Leg/'
        fields = {}
        motion(fields,'Joint',q[:,3+5*i:6+5*i])
        motion(fields,'Foot',foot[:,i])
        fields['Motor/torque'] = torque[sl,i]
        fields['Spring/displacement'] = ds[sl,i]
        fields['Spring/velocity'] = diff(ds)[sl,i]
        fields['Spring/force'] = spring_force(ds,diff(ds))[sl,i]
        for j,key in enumerate(('Fx','Fz')):
            fields['GroundReactionForce/'+key] = force[sl,i,j]
        fields['Playback/pivot'] = q[sl,6+5*i]
        for phase, flag in [('stance', True), ('swing', False)]:
            indices = np.flatnonzero(contact[sl,i] == flag)
            selected = {prefix+k:v[indices] for k,v in fields.items()}
            selected['Timing/sample_index'] = indices
            selected['Timing/time'] = common['Timing/time'][indices]
            np.savez_compressed(directory/(side+'_'+phase+'.npz'), **selected)


if __name__=='__main__':
    import json
    m = model()
    d = mj.MjData(m)
    com,feet,contact,start,end,stride = source()
    # Extend the periodic section for differentiation and filtering across the seam.
    for field in (com,feet):
        field[end:] = field[start:start+len(field)-end]+[stride,0.]
    contact[end:] = contact[start:start+len(contact)-end]
    print('cycle', start,end,stride,flush=True)
    ds = np.zeros(contact.shape)
    for iteration in range(4):
        q,actual = kinematics(m,d,com,feet,ds)
        foot,force,torque,res = dynamics(m,d,q,contact,ds,5.)
        print(iteration, np.max(abs(actual-com)),np.max(abs(foot-feet)),
              np.sqrt(np.mean(res**2,axis=0)),flush=True)
        if iteration < 3:
            # Update passive extension from generalized force imbalance.
            ds = np.clip(gaussian_filter1d(ds-.6*res[:,3:]/17430,3,axis=0),0,.012)
            ds[end-4:] = ds[start-4:start+len(ds)-end]
    baseline = dynamics(m,d,q,contact,ds,0.)[-1]
    def rms(a):
        return float(np.sqrt(np.mean(a*a)))
    report = {}
    for name,a,b,travel in [('startup',0,start,actual[start,0]-actual[0,0]),
                            ('steady',start,end,stride)]:
        save(ROOT/'SLIP_base_traj'/name,q,actual,foot,force,torque,ds,contact,res,travel,a,b)
        report[name] = dict(duration_s=(b-a)*DT,travel_m=travel,
            mean_speed=travel/((b-a)*DT),pitch_rms_before_Nm=rms(baseline[a:b,2]),
            pitch_rms_Nm=rms(res[a:b,2]),pitch_peak_Nm=float(abs(res[a:b,2]).max()),
            translation_rms_N=rms(res[a:b,:2]),passive_rms_N=rms(res[a:b,3:]),
            max_torque_Nm=float(abs(torque[a:b]).max()),
            max_foot_error_m=float(np.linalg.norm(foot[a:b]-feet[a:b],axis=2).max()),
            max_com_error_m=float(np.linalg.norm(actual[a:b]-com[a:b],axis=1).max()))
    report['cycle_pose_error'] = float(abs((q[end]-q[start])-np.r_[stride,np.zeros(12)]).max())
    print(report)
    (ROOT/'SLIP_base_traj/report.json').write_text(json.dumps(report,indent=2)+'\n')

    from package_trajectory import package
    package()
