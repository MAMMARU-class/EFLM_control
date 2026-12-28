from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT/'.deps'))
import mujoco as mj


def model():
    m = mj.MjModel.from_xml_path(str(ROOT/'model/mjcf/scene.xml'))
    motors = m.jnt_dofadr[m.actuator_trnid[:, 0]]
    m.dof_armature[motors] = .00002435 * 36
    m.dof_frictionloss[motors] = .2
    mj.mj_setConst(m, mj.MjData(m))
    return m
