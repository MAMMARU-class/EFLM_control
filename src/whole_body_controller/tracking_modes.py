"""Reference torque playback modes that do not use the whole-body QP."""

import numpy as np


MOTOR_QPOS = (3, 4, 8, 9)
POSITION_GAIN = np.array((15.0, 12.0, 15.0, 12.0))
VELOCITY_GAIN = np.array((0.55, 0.45, 0.55, 0.45))


def command(mode, reference, qpos, qvel):
    torque = reference['tau'].reshape(4).copy()
    if mode == 'direct':
        return torque
    if mode != 'position_pd':
        raise ValueError(f'unknown tracking mode: {mode}')

    target_position = reference['q'][:, :2].reshape(4)
    target_velocity = reference['dq'][:, :2].reshape(4)
    position_error = target_position - qpos[list(MOTOR_QPOS)]
    velocity_error = target_velocity - qvel[list(MOTOR_QPOS)]
    return torque + POSITION_GAIN * position_error + VELOCITY_GAIN * velocity_error
