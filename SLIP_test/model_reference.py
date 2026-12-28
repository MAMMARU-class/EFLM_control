"""Read mass and maximum-extension reference COM from the project MJCF."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

MODEL = Path(__file__).resolve().parents[1] / "src/eflm_description/mjcf/scene.xml"


def reference():
    root = ET.parse(MODEL).getroot()
    body = root.find("worldbody/body")
    joints = ["hip", "knee", "ankle", "spring_pivot", "spring_extension"]
    def array(text, default):
        return np.fromstring(text if text is not None else default, sep=" ")
    def evaluate(q):
        sites, masses = {}, []
        def visit(b, parent_R, parent_p):
            quat = array(b.get("quat"), "1 0 0 0")
            R = parent_R @ Rotation.from_quat(np.roll(quat, -1)).as_matrix()
            p = parent_p + parent_R @ array(b.get("pos"), "0 0 0")
            for j in b.findall("joint"):
                name = j.get("name")
                if name.split("_", 1)[0] not in ("left", "right"):
                    continue
                value = q[joints.index(name.split("_", 1)[1])]
                axis = array(j.get("axis"), "0 1 0")
                if j.get("type") == "slide":
                    p += R @ (axis * value)
                else:
                    pivot = array(j.get("pos"), "0 0 0")
                    new_R = R @ Rotation.from_rotvec(axis * value).as_matrix()
                    p += R @ pivot - new_R @ pivot
                    R = new_R
            inertial = b.find("inertial")
            if inertial is not None:
                masses.append((float(inertial.get("mass")),
                               p + R @ array(inertial.get("pos"), "0 0 0")))
            for s in b.findall("site"):
                sites[s.get("name")] = p + R @ array(s.get("pos"), "0 0 0")
            for child in b.findall("body"):
                visit(child, R, p)
        visit(body, np.eye(3), np.zeros(3))
        total = sum(m for m, _ in masses)
        com = sum(m * p for m, p in masses) / total
        return sites, total, com

    def constraint(q):
        sites, _, _ = evaluate(q)
        delta = sites["left_spring_D"] - sites["left_D"]
        return [delta[0], delta[2], sites["left_Y"][0] - sites["left_O"][0]]
    bounds = [(-.959931, .785398), (-.942478, 1.29154),
              (-3.14, 3.14), (-3.14, 3.14), (-.00276299, .00923701)]
    def length(q):
        sites, _, _ = evaluate(q)
        return sites["left_O"][2] - sites["left_Y"][2]
    result = minimize(lambda q: -length(q), [-.15, .24, -.09, .24, -.00276],
                      bounds=bounds, constraints={"type": "eq", "fun": constraint},
                      method="SLSQP", options={"ftol": 1e-12, "maxiter": 500})
    if not result.success or np.max(np.abs(constraint(result.x))) > 1e-7:
        raise RuntimeError(result.message)
    sites, mass, com = evaluate(result.x)
    hip = (sites["left_O"] + sites["right_O"]) / 2
    return dict(mass=mass, max_hip_to_foot_m=length(result.x),
                com_from_hip_m=(com - hip).tolist(),
                reference_joint_positions=result.x.tolist(),
                reference_definition="maximum extension within joint and spring travel limits; toe Y under hip")
