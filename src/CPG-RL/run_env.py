"""Sagittal biped, world X forward and Z up."""
from collections import deque
import xml.etree.ElementTree as ET
import math
import numpy as np
import gymnasium as gym
import mujoco as mj
from jump_env import BASE_XML, RailJump, motor_bounds, spring_force

SIDES = ('left_', 'right_')
MAX_OMEGA = 2 * np.pi * 4.5
MAX_FREQUENCY_HZ = MAX_OMEGA / (2 * np.pi)


class RunEnv(gym.Env):
    def __init__(self):
        ref = RailJump()
        self.p, self.offset, self.rest = ref.p, ref.angle_offset, ref.extension_ref
        self.pose = ref.solve_initial_pose()[1:]
        root = ET.parse(BASE_XML.with_name('biped.xml')).getroot()
        root.find('compiler').set('meshdir', (BASE_XML.parent/'visual_meshes').as_posix())
        sky = root.find("asset/texture[@type='skybox']")
        if sky is not None:
            sky.set('rgb1', '.09 .21 .34')
            sky.set('rgb2', '.38 .57 .72')
        asset = root.find('asset')
        ET.SubElement(asset, 'texture', name='play_floor_checker', type='2d',
                      builtin='checker', rgb1='.21 .39 .58', rgb2='.14 .29 .47',
                      mark='edge', markrgb='.57 .72 .84',
                      width='512', height='512')
        ET.SubElement(asset, 'material', name='play_floor_material',
                      texture='play_floor_checker', texrepeat='8 8', texuniform='true',
                      reflectance='.08')
        headlight = root.find('visual/headlight')
        if headlight is not None:
            headlight.set('ambient', '.52 .52 .52')
            headlight.set('diffuse', '.68 .68 .68')
        world = root.find('worldbody')
        body = world.find('body')
        # Body CAD axes Z,Y,X map to world X,Z,Y respectively.
        for name, axis in [('forward','0 0 1'), ('vertical','0 1 0')]:
            ET.SubElement(body,'joint',name=name,type='slide',axis=axis,damping='0')
        ET.SubElement(body,'joint',name='pitch',type='hinge',axis='1 0 0',
                      pos='0 -.01255 .1145',damping='0')
        for g in body.iter('geom'):
            g.set('contype','0')
            g.set('conaffinity','0')
        props = dict(solref='.003 1',solimp='.95 .99 .001',
                     friction=f"{self.p['frictionCoefficient']} .005 .0001")
        ET.SubElement(world,'geom',name='floor',type='plane',size='0 0 .05',
                      material='play_floor_material',
                      contype='1',conaffinity='2',**props)
        act = root.find('actuator')
        for side in SIDES:
            act.remove(act.find(f"motor[@joint='{side}ankle']"))
            for i, j in enumerate(('hip','knee')):
                joint = body.find(f".//joint[@name='{side+j}']")
                lo, hi = [self.p[k][i]-self.offset[i] for k in ('jointLower','jointUpper')]
                joint.set('range',f'{lo} {hi}')
            slide = body.find(f".//joint[@name='{side}spring_extension']")
            slide.set('stiffness',str(self.p['ks']))
            slide.set('springref',str(self.rest))
            for link in body.iter('body'):
                for site in link.findall('site'):
                    n = site.get('name')
                    if n in [side+k for k in 'OABCDY']:
                        ET.SubElement(link,'geom',name='hit_'+n,type='cylinder',
                            size='.0125 .0075',pos=site.get('pos','0 0 0'),
                            quat='.70710678 .70710678 0 0',rgba='0 0 0 0',
                            contype='2',conaffinity='1',**props)
        m = self.model = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
        self.data = mj.MjData(m)
        self.ids = m.jnt_dofadr[m.actuator_trnid[:,0]]
        self.slides = [m.joint(s+'spring_extension').id for s in SIDES]
        self.feet = [m.geom('hit_'+s+'Y').id for s in SIDES]
        self.repeat = round(.001/m.opt.timestep)
        assert np.isclose(self.repeat*m.opt.timestep,.001)
        # Four-bar IK lookup at nominal spring length, same branch as RailJump.
        self.k = np.linspace(self.p['jointLower'][1],self.p['jointUpper'][1],2048)[::-1]
        c = .13 + .14*np.exp(1j*self.k)
        v = c-.107
        a = np.angle(v)-np.arccos((abs(v)**2+.03**2-self.p['L3']**2)/(.06*abs(v)))
        end = c+.08*np.exp(1j*a)
        self.radius, self.beta = abs(end), np.angle(end)
        assert np.all(np.diff(self.radius)>0)
        self.action_space = gym.spaces.Box(-1.,1.,(8,),np.float32)
        self.observation_space = gym.spaces.Dict(dict(
            actor=gym.spaces.Box(-np.inf,np.inf,(32,),np.float32),
            critic_extra=gym.spaces.Box(-np.inf,np.inf,(2,),np.float32)))
        self.cap = .5
        self.cap_results = deque(maxlen=20)
        self.results_cap = self.cap
        self.symmetry_period_weight = 1.0
        self.symmetry_torque_weight = 7.0
        self.residual_torque_limit = 3.0
        self.residual_torque_penalty = 36.0

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        d = self.data
        mj.mj_resetData(self.model,d)
        self.episode_start_time = d.time
        d.qpos[1] = .28245
        d.qpos[3:] = np.tile(self.pose,2)
        mj.mj_forward(self.model,d)
        d.qpos[2] = .12
        mj.mj_forward(self.model,d)
        d.qpos[1] += .01245-d.site("left_Y").xpos[2]
        mj.mj_forward(self.model,d)
        self.history = deque([0.], maxlen=26)
        self.reward_totals = {}
        self.previous_pid = np.zeros(4)
        self.previous_residual = np.zeros(4)
        self.phase_unwrapped = np.array([0.,np.pi])
        self.cycle_start = [0., None]
        self.cycle_samples = [[], []]
        self.completed_cycles = [deque(), deque()]
        if options and 'target' in options:
            self.target = float(options['target'])
            if not .5 <= self.target < float('inf'):
                raise ValueError('target speed must be finite and at least 0.5 m/s')
        elif self.np_random.random() < .5:
            self.target = self.cap
        else:
            self.target = self.np_random.uniform(.5, self.cap)
        timing_speed = max(.5, self.target)
        self.acceleration_steps = math.ceil(2 * timing_speed / .01)
        self.episode_steps = math.ceil(6 * timing_speed / .01)
        self.planned_duration = self.episode_steps * .01
        self.speed_eval_start_time = None
        self.speed_eval_start_x = None
        self.curriculum_recorded = False
        self.theta = np.array([0.,np.pi])
        self.r = np.ones(2)
        self.dr = np.zeros(2)
        self.freq = np.full(2,2.25)
        self.steps = self.streak = self.switches = self.last = 0
        self.promoted = False
        self.contacts()
        return self.obs(), {}

    def contacts(self):
        self.touch = np.zeros(2)
        bad = False
        for c in self.data.contact:
            if c.dist > 0:
                continue
            g = max(c.geom)
            if g in self.feet:
                self.touch[self.feet.index(g)] = 1
            else:
                bad = True
        return bad

    def obs(self):
        d = self.data
        actor = np.r_[self.target,d.qvel[2],d.qpos[2],d.body('body').xpos[2],
                     d.qpos[self.ids],d.qvel[self.ids]/20,self.touch,
                     self.r,np.sin(self.theta),np.cos(self.theta),self.dr/75,
                     self.freq/MAX_FREQUENCY_HZ,self.previous_pid/9,
                     self.previous_residual/3].astype(np.float32)
        return dict(actor=actor, critic_extra=d.qvel[:2].astype(np.float32))

    def step(self, action):
        u = np.clip(action,-1,1)
        mu = 1.5+.5*u[:2]
        self.freq = .5*MAX_FREQUENCY_HZ*(1+u[2:4])
        residual = self.residual_torque_limit*u[4:8]
        d, m = self.data, self.model
        start_time = d.time
        reason = ''
        symmetry_time_error = 0.
        symmetry_torque_error = 0.
        pid_integral = np.zeros(4)
        residual_integral = np.zeros(4)
        action_elapsed = 0.
        for _ in range(10):
            self.dr += .001*150*(37.5*(mu-self.r)-self.dr)
            self.r += .001*self.dr
            self.theta = (self.theta+.002*np.pi*self.freq)%(2*np.pi)
            sn = np.sin(self.theta)
            x = -.09*(self.r-1)*np.cos(self.theta)
            z = -.27+np.where(sn>0,.045,.012)*sn
            dist = np.hypot(x,z)
            hip = np.arctan2(-z,x)-np.interp(dist,self.radius,self.beta)
            knee = np.interp(dist,self.radius,self.k)
            q = np.clip(np.column_stack((hip,knee)),self.p['jointLower'],self.p['jointUpper'])
            desired = (q-self.offset).ravel()
            request = 55*(desired-d.qpos[self.ids])-1.2*d.qvel[self.ids]
            phase_before = self.phase_unwrapped.copy()
            self.phase_unwrapped += .002*np.pi*self.freq
            pid_integral += request*.001
            residual_integral += residual*.001
            action_elapsed += .001
            for _ in range(self.repeat):
                speed = d.qvel[self.ids]
                lo, hi = motor_bounds(speed,self.p)
                d.ctrl[:] = np.clip(request+residual,lo,hi)
                for j in self.slides:
                    d.qfrc_applied[j] = spring_force(d.qpos[j]-self.rest,self.p)
                mj.mj_step(m,d)
                if np.max(abs(d.qvel[self.ids])) > self.p['rpmLimit']*np.pi/30:
                    reason = 'overspeed'
                    break
                angles = d.qpos[self.ids].reshape(2,2)+self.offset
                if np.any(angles<self.p['jointLower']-.00872665) or np.any(angles>self.p['jointUpper']+.00872665):
                    reason = 'joint_limit'
                    break
            for side in range(2):
                boundary = 2*np.pi*(math.floor(phase_before[side]/(2*np.pi))+1)
                phase_now = self.phase_unwrapped[side]
                if self.cycle_start[side] is None:
                    if phase_now >= boundary:
                        self.cycle_start[side] = d.time
                        self.cycle_samples[side] = [(0.,d.ctrl[2*side:2*side+2].copy())]
                else:
                    relative = (phase_now-2*np.pi*math.floor(phase_before[side]/(2*np.pi)))/(2*np.pi)
                    self.cycle_samples[side].append((min(relative,1.),d.ctrl[2*side:2*side+2].copy()))
                    if phase_now >= boundary:
                        samples = self.cycle_samples[side]
                        phases = np.array([item[0] for item in samples])
                        torques = np.array([item[1] for item in samples])
                        grid = np.linspace(0.,1.,64)
                        wave = np.column_stack([np.interp(grid,phases,torques[:,joint]) for joint in range(2)])
                        self.completed_cycles[side].append((d.time-self.cycle_start[side],wave))
                        self.cycle_start[side] = d.time
                        self.cycle_samples[side] = [(0.,d.ctrl[2*side:2*side+2].copy())]
            while self.completed_cycles[0] and self.completed_cycles[1]:
                left = self.completed_cycles[0].popleft()
                right = self.completed_cycles[1].popleft()
                symmetry_time_error += ((left[0]-right[0])/.1)**2
                symmetry_torque_error += np.mean(((left[1]-right[1])/9.)**2)
            if reason:
                break
        if action_elapsed:
            self.previous_pid = pid_integral/action_elapsed
            self.previous_residual = residual_integral/action_elapsed
        mj.mj_forward(m,d)
        self.steps += 1
        if self.contacts() or abs(d.qpos[2])>.85 or d.body('body').xpos[2]<.15:
            reason = 'fall'
        if d.warning.number.any() or not np.isfinite(d.qpos).all():
            raise FloatingPointError('MuJoCo instability')
        if self.steps == self.acceleration_steps:
            self.history.clear()
            self.speed_eval_start_time = d.time
            self.speed_eval_start_x = float(d.qpos[0])
        self.history.append(float(d.qpos[0]))
        velocity = ((self.history[-1]-self.history[0])/(.01*(len(self.history)-1))
                    if len(self.history)>1 else 0.0)
        evaluating_speed = self.steps > self.acceleration_steps
        instantaneous_error = abs(d.qvel[0]-self.target)
        foot = int(self.touch[0]-self.touch[1])
        elapsed = d.time - start_time
        episode_done = bool(reason) or self.steps >= self.episode_steps
        speed_eval_time = (max(0., d.time-self.speed_eval_start_time)
                           if self.speed_eval_start_time is not None else 0.)
        final_mean_speed = ((d.qpos[0]-self.speed_eval_start_x)/speed_eval_time
                            if speed_eval_time > 0 else 0.)
        stable_walking = (
            not reason
            and abs(d.qpos[2]) <= np.deg2rad(20)
            and abs(d.qvel[2]) <= 2.0
            and velocity >= max(.1, .2 * self.target)
        )
        components = {
            'tracking': (2 * speed_eval_time/.01
                         * np.exp(-((final_mean_speed-self.target)/.35)**2)
                         if episode_done and speed_eval_time > 0 else 0.),
            'instantaneous_speed': (elapsed/.01 * np.exp(-(instantaneous_error/.35)**2)
                                    if evaluating_speed else 0.),
            'upright': .15 * (1 - (d.qpos[2] / np.deg2rad(30))**2),
            'stable_walking': 4.5 * elapsed / self.planned_duration if stable_walking else 0.,
            'support': .15 * abs(foot),
            'angular_velocity': -(.04 / 3) * d.qvel[2]**2,
            'torque': -.00055 * np.sum(d.ctrl**2),
            'residual_torque': -self.residual_torque_penalty * elapsed/self.planned_duration
                               * np.mean((residual/self.residual_torque_limit)**2),
            'symmetry_period': -self.symmetry_period_weight*symmetry_time_error,
            'symmetry_torque': -self.symmetry_torque_weight*symmetry_torque_error,
        }
        if reason:
            components['failure'] = -36.0 if reason == 'fall' else -12.0
        reward = sum(components.values())
        for key, value in components.items():
            self.reward_totals[key] = self.reward_totals.get(key, 0.) + value
        self.update_curriculum(final_mean_speed, reason)
        info = dict(target=self.target, speed=velocity, cap=self.cap,
                    final_mean_speed=final_mean_speed if episode_done else 0.,
                    alive_time=d.time-self.episode_start_time,
                    reason=reason, streak=self.streak, switches=self.switches,
                    cap_trials=len(self.cap_results),
                    cap_successes=sum(self.cap_results),
                    reward_components=components, reward_totals=self.reward_totals.copy())
        return self.obs(), float(reward), bool(reason), self.steps>=self.episode_steps and not reason, info

    def update_curriculum(self, final_mean_speed, reason):
        if self.results_cap != self.cap:
            self.cap_results.clear()
            self.results_cap = self.cap
        if self.curriculum_recorded or self.target != self.cap:
            return
        finished = bool(reason) or self.steps >= self.episode_steps
        if not finished:
            return
        success = (not reason and self.steps >= self.episode_steps
                   and final_mean_speed >= .8 * self.target)
        self.streak = int(success)
        self.cap_results.append(bool(success))
        self.curriculum_recorded = True
        if len(self.cap_results) == 20 and all(self.cap_results):
            self.cap += .5
            self.results_cap = self.cap
            self.cap_results.clear()
            self.promoted = True
