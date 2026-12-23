"""Write reference answers for the kinematics tests.

The arm is described here as a chain of elementary moves read off the drawing
(go up 290 mm, turn about Z, turn about Y, ...). The JavaScript code uses a
Denavit-Hartenberg table instead, so the two descriptions are independent and a
mistake in either one shows up as a mismatch.

Needs: pip install roboticstoolbox-python
"""
import json
import pathlib

import numpy as np
import roboticstoolbox as rtb
from spatialmath import SE3

D1, A2, A3, D4, D6, TOOL = 0.290, 0.270, 0.070, 0.302, 0.072, 0.080
LIMITS_DEG = [(-165, 165), (-110, 110), (-110, 70), (-160, 160), (-120, 120), (-400, 400)]


def build_robot():
    E = rtb.ET
    ets = (
        E.tz(D1) * E.Rz() * E.Ry() * E.tz(A2) * E.Ry() * E.tz(A3) * E.Rx()
        * E.tx(D4) * E.Ry() * E.tx(D6) * E.Rx()
        # tool frame: Z out of the flange, X up at the zero pose
        * E.Ry(np.pi / 2) * E.Rz(np.pi) * E.tz(TOOL)
    )
    return rtb.Robot(ets, name="reference")


def main():
    rng = np.random.default_rng(1)
    robot = build_robot()
    lo, hi = np.radians(np.array(LIMITS_DEG, dtype=float)).T

    poses = [np.zeros(6), np.array([0.3, 0.2, -0.4, 0.5, 0.9, -0.7])]
    poses += [rng.uniform(lo, hi) for _ in range(198)]
    fk = []
    for q in poses:
        T = robot.fkine(q).A
        fk.append({
            "q": q.tolist(),
            "p": T[:3, 3].tolist(),
            "R": T[:3, :3].reshape(9).tolist(),
            "J": robot.jacob0(q).reshape(36).tolist(),
        })

    # Every distinct joint solution a numeric solver finds from many random starts.
    # A spherical-wrist arm without a shoulder offset has 8 for a generic pose.
    ik = []
    while len(ik) < 12:
        q = rng.uniform(lo, hi)
        q[4] = rng.choice([-1, 1]) * rng.uniform(0.4, 1.8)   # keep off the wrist singularity
        q[2] = rng.uniform(-0.9, 0.9)                        # keep off the elbow singularity
        wrist_r = A2 * np.sin(q[1]) + np.hypot(A3, D4) * np.sin(q[1] + q[2] + np.arctan2(D4, A3))
        if abs(wrist_r) < 0.1:                               # keep off the shoulder singularity
            continue
        T = robot.fkine(q)
        found = []
        for _ in range(500):
            res = robot.ets().ik_LM(T, q0=rng.uniform(-np.pi, np.pi, 6),
                                    tol=1e-20, slimit=1, ilimit=200, joint_limits=False)
            if not res.success:
                continue
            sol = (res.q + np.pi) % (2 * np.pi) - np.pi
            if np.abs(robot.fkine(sol).A - T.A).max() > 1e-8:
                continue
            if all(np.abs((sol - s + np.pi) % (2 * np.pi) - np.pi).max() > 1e-4 for s in found):
                found.append(sol)
        A = T.A
        ik.append({"p": A[:3, 3].tolist(), "R": A[:3, :3].reshape(9).tolist(),
                   "solutions": [s.tolist() for s in found]})

    out = pathlib.Path(__file__).resolve().parents[2] / "test" / "fixtures" / "kinematics.json"
    out.write_text(json.dumps({"generator": f"roboticstoolbox {rtb.__version__}", "fk": fk, "ik": ik}))
    print("poses", len(fk), "ik targets", len(ik), "solution counts", [len(t["solutions"]) for t in ik])


if __name__ == "__main__":
    main()
