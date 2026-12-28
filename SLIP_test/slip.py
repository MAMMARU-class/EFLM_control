"""Planar actuated SLIP with gradual speed feedback and bounded axial work."""
from dataclasses import dataclass
import math
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import minimize_scalar


@dataclass
class Config:
    mass: float
    length: float = .28
    stiffness: float = 6000.
    gravity: float = 9.81
    speed: float = 1.
    initial_vz: float = 0.
    initial_tilt: float = .035
    max_hip_length: float = .344670281
    com_offset_x: float = -.002715014
    com_offset_z: float = -.031501981
    duration: float = 8.
    sample_dt: float = .002


def bezier(points, s):
    return sum(math.comb(5, i) * (1-s)**(5-i) * s**i * p
               for i, p in enumerate(np.asarray(points)))


def swing(start, end, begin, finish, time):
    """World-frame endpoint velocities are exactly zero (P1=P0, P4=P5)."""
    a, b = np.array([start, 0.]), np.array([end, 0.])
    points = [a, a, a + [0, .12], b + [0, .12], b, b]
    return bezier(points, np.clip((time-begin)/(finish-begin), 0, 1))


def stance(config, initial, foot, desired_speed=None):
    c = config
    if desired_speed is None:
        desired_speed = initial[2]
    desired_energy = c.mass*c.gravity*.298 + .5*c.mass*desired_speed**2
    def rhs(t, y):
        delta = y[:2] - [foot, 0.]
        length = np.linalg.norm(delta)
        compression = max(c.length-length, 0.)
        radial_speed = np.dot(delta, y[2:])/length
        energy = .5*c.mass*np.dot(y[2:],y[2:])+c.mass*c.gravity*y[1]+.5*c.stiffness*compression**2
        # Bounded axial actuator replaces the former imposed startup velocity.
        extra = np.clip(45*(desired_energy-energy), -25., 35.)
        extra *= compression/(compression+.002)
        extra *= np.clip(radial_speed/.15, 0., 1.)
        force = max(c.stiffness*compression+extra,0.) * delta / length
        return [*y[2:], force[0]/c.mass, force[1]/c.mass-c.gravity]
    def liftoff(t, y):
        return np.linalg.norm(y[:2]-[foot, 0.])-c.length
    liftoff.direction = 1
    liftoff.terminal = True
    def fall(t, y):
        return y[1]-.08
    fall.direction = -1
    fall.terminal = True
    sol = solve_ivp(rhs, [0, .6], initial, events=[liftoff, fall],
                    max_step=.003, rtol=1e-9, atol=1e-11, dense_output=True)
    if not len(sol.t_events[0]):
        raise RuntimeError("SLIP fell before liftoff")
    return sol


def plan(c):
    # Both feet coincide under the point mass at t=0. Left starts swinging first.
    y = np.array([c.length*np.sin(c.initial_tilt), c.length*np.cos(c.initial_tilt), 0., 0.])
    time, active = 0., 1
    feet = [0., 0.]
    segments, contacts, flights = [], [[], []], []
    while time < c.duration + .8:
        if len(segments)>500: raise RuntimeError(f"Too many transitions at {time}, {y}")
        desired_speed = y[2]+np.clip(.15*(c.speed-y[2]), -.06, .06)
        sol = stance(c, y, feet[active], desired_speed)
        finish = time + sol.t[-1]
        segments.append((time, finish, "stance", active, feet[active], sol.sol))
        contacts[active].append((time, finish, feet[active]))
        y, time = sol.y[:, -1], finish
        if time >= c.duration + .8:
            break
        # Shoot a touchdown angle to recover the desired forward speed at next liftoff.
        def candidate(angle):
            z = c.length*np.cos(angle)
            discriminant = y[3]**2 + 2*c.gravity*(y[1]-z)
            if discriminant < 0:
                raise RuntimeError("Unreachable touchdown")
            dt = (y[3]+np.sqrt(discriminant))/c.gravity
            if dt <= 0:
                raise RuntimeError("No positive flight")
            land = y + np.array([y[2]*dt, y[3]*dt-.5*c.gravity*dt*dt,
                                 0., -c.gravity*dt])
            foot = land[0]+c.length*np.sin(angle)
            result = stance(c, land, foot, desired_speed)
            return dt, land, foot, result
        def objective(angle):
            try:
                dt, land, foot, result = candidate(angle)
                return (result.y[2, -1]-desired_speed)**2
            except RuntimeError:
                return 1e6
        angles = np.linspace(-.08, .4, 22)
        errors = np.array([objective(a) for a in angles])
        index = int(np.argmin(errors))
        optimum = minimize_scalar(objective, bounds=(angles[max(0,index-1)],
                                  angles[min(len(angles)-1,index+1)]), method="bounded")
        dt, land, foot, _ = candidate(optimum.x)
        start = y.copy()
        def ballistic(t, start=start):
            return start[:, None] + np.array([start[2]*t,
                    start[3]*t-.5*c.gravity*t*t, np.zeros_like(t), -c.gravity*t])
        segments.append((time, time+dt, "flight", -1, None, ballistic))
        flights.append((time, time+dt))
        time += dt
        active = 1-active
        feet[active] = foot
        y = land

    times = np.arange(0, c.duration, c.sample_dt)
    state = np.empty((len(times), 4))
    foot_path = np.zeros((len(times), 2, 2))
    touch = np.zeros((len(times), 2), dtype=bool)
    spring = np.zeros(len(times))
    for begin, end, kind, leg, foot, evaluate in segments:
        mask = (times >= begin) & (times < end)
        if not mask.any():
            continue
        state[mask] = evaluate(times[mask]-begin).T
        if kind == "stance":
            touch[mask, leg] = True
            spring[mask] = .5*c.stiffness*(c.length-np.linalg.norm(
                state[mask, :2]-[foot,0.], axis=1))**2
    for leg in range(2):
        previous_end, previous_foot = 0., 0.
        for begin, end, foot in contacts[leg]:
            mask = (times >= previous_end) & (times < begin)
            for index in np.flatnonzero(mask):
                foot_path[index, leg] = swing(previous_foot, foot, previous_end,
                                              begin, times[index])
            mask = (times >= begin) & (times < end)
            foot_path[mask, leg, 0] = foot
            previous_end, previous_foot = end, foot
        mask = times >= previous_end
        foot_path[mask, leg, 0] = previous_foot
    hip = state[:,:2]-[c.com_offset_x,c.com_offset_z]
    hip_lengths = np.linalg.norm(hip[:,None,:]-foot_path,axis=2)
    if hip_lengths.max() > c.max_hip_length+1e-7:
        raise RuntimeError(f"Physical hip reach exceeded: {hip_lengths.max():.6f} m")
    energy = .5*c.mass*np.sum(state[:,2:]**2,axis=1)+c.mass*c.gravity*state[:,1]+spring
    return dict(time=times, state=state, feet=foot_path, contact=touch,
                energy=energy, hip_lengths=hip_lengths, flights=np.array([pair for pair in flights if pair[0] < c.duration]), contacts=contacts)
