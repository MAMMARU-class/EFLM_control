"""Run before tracking_ctrl. Compare matching simulation timestamps only."""
import time
import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray

rclpy.init()
node = rclpy.create_node('evaluate_estimator')
samples = [{}, {}, {}]
last = time.monotonic()
def record(msg, i):
    global last
    last = time.monotonic()
    samples[i][round(msg.data[0]*500)] = list(msg.data)

for i, topic in enumerate(['ground_truth/control_state', 'control_state', 'estimator/diagnostics']):
    node.create_subscription(Float64MultiArray, topic, lambda msg, i=i: record(msg, i), 100)
while time.monotonic()-last < (1 if samples[1] else 15):
    rclpy.spin_once(node, timeout_sec=.1)
keys = sorted(set(samples[0]).intersection(*samples[1:]))
if not keys:
    raise RuntimeError('No matching samples')
truth, est, diag = [np.array([s[k] for k in keys]) for s in samples]
def rms(a):
    return np.sqrt(np.mean(a*a,axis=0))
print('samples', len(keys), 'base RMS z vz', rms((est-truth)[:,[2,15]]),
      'final z error',est[-1,2]-truth[-1,2], 'runtime us mean/p99/max',
      np.mean(diag[:,-1]),*np.percentile(diag[:,-1],[99,100]))
# Ground-truth link poses and velocities, including the two spring bodies.
q, v = truth[:,1:14].T, truth[:,14:27].T
def offset(theta, rate, x, z=0):
    return np.array([z*np.cos(theta)-x*np.sin(theta),
                     -rate*(x*np.cos(theta)+z*np.sin(theta))])
hip = np.array([q[1]-.01255,v[1]]) + offset(q[2],v[2],-.1145,.01255)
rel = .524106*offset(q[2],v[2],-.029111,.048024)+.735972*offset(q[2],v[2],0,.000002)
for k in [3,8]:
    t,w=q[2]+q[k]+2*np.arctan2(.5373,.843391),v[2]+v[k]
    b,d=t+q[k+1]+2*np.arctan2(.573576,.819152),w+v[k+1]
    knee=offset(t,w,.13)
    rel+=.753942*offset(t,w,.024578,.003297)+.129376*(knee+offset(b,d,.031476,.001273))
    rel+=.036148*(knee+offset(b,d,.14)+offset(t+q[k+1]+q[k+2],d+v[k+2],.024164,-.002675))
    r,u=t+2*np.arctan2(.592975,.805221)+q[k+3],w+v[k+3]
    lower=offset(r,u,.137763+q[k+4]-.03722)
    lower[1]-=v[k+4]*np.sin(r)
    rel+=.083999*offset(t,w,.107)+.065788*offset(r,u,.059368,-.001283)+.018211*lower
mass=.524106+.735972+2*(.753942+.129376+.036148+.083999)
print('CoM RMS z vz',rms(diag[:,1:3]-(hip+rel/mass).T))
air=(truth[:,27]+truth[:,30])==0
if air.any():
    print('both airborne total Fz RMS',rms(diag[air,3]+diag[air,4]))
for i in [27,30]:
    t,e = truth[:,i],est[:,i]
    print(i,'false stance/swing samples',sum(e>t),sum(e<t),
          'Fz RMS',rms(est[:,i+2]-truth[:,i+2]),'flight RMS',rms(est[t==0,i+2]))
    for sign in [1,-1]:
        def events(x):
            return np.array(keys)[1:][(np.diff(x)==sign)&(np.diff(keys)==1)]
        print('raw events',len(events(t)),len(events(e)))
        def sustained(x):
            # Suppress brief contact chatter on both signals for event timing.
            filtered=x.copy()
            for j in range(2,len(x)-2):
                filtered[j]=sum(x[j-2:j+3])>=3
            return events(filtered)
        pending = list(sustained(e))
        delays=[]
        for a in sustained(t):
            if pending:
                b=min(pending,key=lambda b:abs(b-a))
                if abs(b-a)<=25:
                    delays.append(2*(b-a))
                    pending.remove(b)
        print('TD' if sign==1 else 'LO','delay ms median/min/max',
              np.percentile(delays,[50,0,100]) if delays else None,
              'missed/extra',len(sustained(t))-len(delays),len(pending))
