from io import BytesIO
from zipfile import ZipFile
import numpy as np


def read_plan(path, cycles):
    parts = []
    with ZipFile(path) as archive:
        marker = 'startup/common.npz'
        roots = [n[:-len(marker)] for n in archive.namelist()
                 if n == marker or n.endswith('/' + marker)]
        if len(roots) != 1:
            raise ValueError(f'Expected one {marker} in {path}')
        def load(name):
            with np.load(BytesIO(archive.read(roots[0]+name+'.npz'))) as f:
                return dict(f)
        for segment in ('startup', 'steady'):
            c = load(segment+'/common')
            t = c['Timing/time']
            np.testing.assert_allclose(t, np.arange(len(t))*.002)
            fields = dict(contact=c['Timing/contact_schedule'], body=c['Body/position'],
                          com=c['CoM/position'], com_v=c['CoM/velocity'],
                          com_a=c['CoM/acceleration'], body_v=c['Body/velocity'])
            for key, size in [('q',3),('dq',3),('tau',2),('foot',2),('vel',2),
                              ('acc',2),('force',2),('spring',1),('pivot',1)]:
                fields[key] = np.full((len(t),2,size),np.nan)
            for i, side in enumerate(('left','right')):
                for phase in ('stance','swing'):
                    leg = load(segment+'/'+side+'_'+phase)
                    ix = leg['Timing/sample_index']
                    np.testing.assert_array_equal(ix,np.flatnonzero(fields['contact'][:,i]==(phase=='stance')))
                    def get(key):
                        return leg[side.title()+'Leg/'+key]
                    for key,name in [('q','Joint/position'),('dq','Joint/velocity'),('tau','Motor/torque'),
                                     ('foot','Foot/position'),('vel','Foot/velocity'),('acc','Foot/acceleration'),
                                     ('spring','Spring/displacement'),('pivot','Playback/pivot')]:
                        fields[key][ix,i] = get(name).reshape(len(ix),-1)
                    fields['force'][ix,i] = np.column_stack([get('GroundReactionForce/'+axis) for axis in ('Fx','Fz')])
            for k in range(cycles if segment=='steady' else 1):
                part = fields.copy()
                for key in ('body','com','foot'):
                    part[key] = fields[key]+[k*c['Metadata/stride_length'],0]
                parts.append(part)
    result = {key:np.concatenate([part[key] for part in parts]) for key in fields}
    if not all(np.isfinite(x).all() for x in result.values()):
        raise ValueError('invalid reference')
    return result


def initial(plan):
    q = np.zeros((3,13))
    q[:,:2] = plan['body'][:3]
    for i,j in enumerate((3,8)):
        q[:,j:j+3] = plan['q'][:3,i]
        q[:,j+3] = plan['pivot'][:3,i,0]
        q[:,j+4] = plan['spring'][:3,i,0]-.00276299
    return q[0].tolist(),np.gradient(q,.002,axis=0)[0].tolist()
