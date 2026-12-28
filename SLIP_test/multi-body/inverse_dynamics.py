"""Closed-chain inverse dynamics used by torque generation."""
from common import mj, np
from scipy.optimize import nnls

DT = .002
SIDES = ('left', 'right')


def diff(x):
    return np.gradient(x, DT, axis=0, edge_order=2)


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

