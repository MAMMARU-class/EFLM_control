from scipy import sparse
import osqp
import numpy as np
import mujoco as mj


def solve(m,d,r,contact,support):
    # Decision vector: 13 accelerations, 4 torques, 4 ground forces, 4 closure reactions.
    E = np.eye(25)
    acc, motor, force, closure = E[:13], E[13:17], E[17:21], E[21:]
    mass = np.empty((13,13))
    mj.mj_fullM(m,d,mass)
    dynamics = mass@acc
    ids = [3,4,8,9]
    dynamics[ids] -= motor
    rhs = d.qfrc_passive-d.qfrc_bias
    rhs[2] += support
    ds = d.qpos[[7,12]]-m.qpos_spring[[7,12]]
    u = np.clip(ds/.00005,0,1)
    rhs[[7,12]] -= 3.4*u*u*(3-2*u)+5e4*(np.maximum(ds-.012,0)**1.2-np.maximum(-ds,0)**1.2)
    rows,low,high,tasks,goals = [],[],[],[],[]
    def bound(A,l,h):
        rows.append(A)
        low.extend(np.broadcast_to(l,len(A)))
        high.extend(np.broadcast_to(h,len(A)))
    def task(A,b,w):
        tasks.append(w*A)
        goals.extend(w*np.atleast_1d(b))
    def site(name):
        point = d.site(name)
        J,D = np.empty((3,13)),np.empty((3,13))
        mj.mj_jacSite(m,d,J,None,point.id)
        mj.mj_jacDot(m,d,D,None,point.xpos,m.site_bodyid[point.id])
        return J[[0,2]],D[[0,2]]@d.qvel
    for i,side in enumerate(('left','right')):
        sl = slice(2*i,2*i+2)
        J,b = site(side+'_Y')
        A,a = site(side+'_D')
        B,c = site(side+'_spring_D')
        dynamics -= J.T@force[sl]+(A-B).T@closure[sl]
        bound((A-B)@acc,c-a,c-a)
        if contact[i]:
            f = force[sl]
            bound(np.array([[1,-.4],[-1,-.4]])@f,-np.inf,0)
            task(f,r['force'][i],.06)
            task(J@acc,-b-60*J@d.qvel,.2)
        else:
            bound(force[sl],0,0)
            error = r['foot'][i]-d.site(side+'_Y').xpos[[0,2]]
            task(J@acc,r['acc'][i]+900*error+50*(r['vel'][i]-J@d.qvel)-b,.05)
    bound(dynamics,rhs,rhs)
    rpm = d.qvel[ids]*30/np.pi
    bound(motor,-np.clip((285+rpm)*9/130,0,9),np.clip((285-rpm)*9/130,0,9))
    # Brake toward the admissible angle/velocity interval near a joint stop.
    horizon = .015
    angles = d.qpos[ids]
    speed = d.qvel[ids]
    lower,upper = m.jnt_range[ids].T
    vmax = 285*np.pi/30
    desired = np.clip(speed,(lower-angles)/horizon,(upper-angles)/horizon)
    desired = np.clip(desired,-vmax,vmax)
    braking = desired != speed
    if braking.any():
        task(acc[ids][braking],(desired-speed)[braking]/horizon,.08)
    task(motor,r['tau'].ravel(),.35)
    task(acc[ids],1500*(r['q'][:,:2].ravel()-d.qpos[ids])+60*(r['dq'][:,:2].ravel()-d.qvel[ids]),.02)
    task(acc[2:3],-1200*d.qpos[2]-60*d.qvel[2],.08)
    J = np.empty((3,13))
    mj.mj_jacSubtreeCom(m,d,J,1)
    J = J[[0,2]]
    task(J@acc,r['com_a']+200*(r['com']-d.subtree_com[1,[0,2]])+25*(r['com_v']-J@d.qvel),.12)
    T = np.vstack(tasks)
    qp = osqp.OSQP()
    qp.setup(P=sparse.csc_matrix(T.T@T+1e-7*E),q=-T.T@goals,A=sparse.csc_matrix(np.vstack(rows)),
             l=np.array(low),u=np.array(high),verbose=False,eps_abs=1e-5,eps_rel=1e-5)
    result = qp.solve()
    if result.info.status_val not in (1,2):
        raise RuntimeError(result.info.status)
    return result.x[13:17]
