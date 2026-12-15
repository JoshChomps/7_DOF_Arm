#!/usr/bin/env python3
"""First-order strength and stiffness of the printed links (docs/21 §6): bending stress at each link's weakest section.

    python tools/link_strength.py

Load: the gravity moment of everything a link carries (arm.toml masses + 1 kg at the TCP) about the link's root,
worst over random poses, split into the component about the plate's stiff in-plane axis and the rest (out of
plane), x 1.5 for acceleration. Stress = M_out / Z_out + M_in / Z_in using exact parallel-axis section properties
for each rectangular or ribbed C-channel section (mm, from tools/fusion_arm_links.py). Allowable for printed PETG:
15 MPa (across layers, about half the in-layer strength); "CHECK" if over. Also screens static elastic TCP droop
at horizontal reach (E = 2.0 GPa for printed PETG). Beam theory on plates with holes: a screening, not FEA.
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "software"))
from deskarm import load_arm  # noqa: E402
from deskarm.kinematics import G  # noqa: E402

DYN, ALLOW, PAYLOAD, E_PETG = 1.5, 15.0, 1.0, 2000.0   # E_PETG in MPa (N/mm^2)

# (member, carried by joint index, root at zero pose (m, base frame), plate normal at zero pose,
#  section dict: b_out (mm), t (mm), nf (flanges), tf (mm), hf (mm), cutout (mm, optional), f_off (mm, optional),
#  effective span L_eff (mm), description)
LINKS = [
    ("stand left (window)", 0, (0, -0.089, 0.114), (0, 1, 0),
     dict(b_out=116, t=12, nf=2, tf=10, hf=21, cutout=62, f_off=37.0), 60.0,
     "x -95..-83 + 2x10x21 flanges across motor window"),
    ("link 2 side plate", 1, (0, -0.050, 0.250), (0, 1, 0),
     dict(b_out=120, t=8, nf=2, tf=8, hf=16), 52.0,
     "x -54..-46 + 2x8x16 ribs above J2 flange"),
    ("link 3 arm (root)", 2, (0, -0.043, 0.3235), (0, 0, 1),
     dict(b_out=60, t=12, nf=0, tf=0, hf=0), 12.0,
     "z 317.5..329.5 at J3 bolt circle (12 mm transition)"),
    ("link 3 arm (ribbed)", 2, (0, -0.065, 0.3235), (0, 0, 1),
     dict(b_out=60, t=12, nf=2, tf=7, hf=15), 34.0,
     "z 317.5..329.5 + 2x7x15 ribs, x -88.5..-55"),
    ("link 3 U-collar", 2, (0, -0.0835, 0.3535), (0, 1, 0),
     dict(b_out=124, t=10, nf=2, tf=8, hf=14), 70.0,
     "x -88.5..-78.5 + 2x8x14 flanges below J4 passage"),
    ("forearm side plate", 3, (0, -0.047, 0.425), (0, 1, 0),
     dict(b_out=88, t=10, nf=2, tf=6.5, hf=14), 30.0,
     "x -52..-42 + 2x6.5x14 side-rib gussets"),
    ("link 5 arm", 4, (0, -0.045, 0.499), (0, 0, 1),
     dict(b_out=64, t=10, nf=2, tf=7, hf=14), 38.0,
     "z 494..504 + 2x7x14 upward ribs"),
    ("link 5 collar", 4, (0, -0.065, 0.525), (0, 1, 0),
     dict(b_out=92, t=10, nf=2, tf=7, hf=12), 66.0,
     "x -70..-60 + 2x7x12 vertical flanges"),
    ("link 6 side plate", 5, (0, -0.038, 0.610), (0, 1, 0),
     dict(b_out=64, t=8, nf=2, tf=6, hf=8), 32.0,
     "x -42..-34 + 2x6x8 edge flanges"),
]


def section_props(b_out, t, nf=0, tf=0.0, hf=0.0, cutout=0.0, f_off=None):
    """Exact parallel-axis (I_out, Z_out, I_in, Z_in) in mm^4 and mm^3 for a rectangular or ribbed C-channel section."""
    b_net = b_out - cutout
    aw = b_net * t
    yw = t / 2.0
    iw0 = b_net * t ** 3 / 12.0
    bf = nf * tf
    af = bf * hf
    yf = t + hf / 2.0
    if0 = bf * hf ** 3 / 12.0
    ybar = (aw * yw + af * yf) / (aw + af)
    i_out = iw0 + aw * (yw - ybar) ** 2 + if0 + af * (yf - ybar) ** 2
    c_out = max(ybar, t + hf - ybar)
    z_out = i_out / c_out
    off = (b_out - tf) / 2.0 if f_off is None else f_off
    i_in = t * (b_out ** 3 - cutout ** 3) / 12.0 + nf * (hf * tf ** 3 / 12.0 + hf * tf * off ** 2)
    z_in = i_in / (b_out / 2.0)
    return i_out, z_out, i_in, z_in


def _moment_at(arm, link, root, normal, q, payload=PAYLOAD):
    L0 = arm.link_frames(np.zeros(arm.n))
    Lq = arm.link_frames(q)
    T = lambda k: Lq[k] @ np.linalg.inv(L0[k])
    R = T(link)
    r0, nrm = (R @ np.append(root, 1.0))[:3], R[:3, :3] @ np.asarray(normal, float)
    M = np.zeros(3)
    for m in arm.masses:
        if m.link >= link:
            M += np.cross((T(m.link) @ np.append(m.pos, 1.0))[:3] - r0, [0, 0, -m.mass * G])
    tcp = arm.fk(q)[:3, 3]
    M += np.cross(tcp - r0, [0, 0, -payload * G])
    out_of_plane = np.linalg.norm(M - (M @ nrm) * nrm)
    return abs(M @ nrm), out_of_plane, float(np.linalg.norm(tcp - r0))


def moments(arm, link, root, normal, n=3000, seed=0):
    """Worst |M| about the plate's in-plane stiff axis and out of plane (N m), over random poses."""
    rng = np.random.default_rng(seed)
    L0 = arm.link_frames(np.zeros(arm.n))
    lumps = [(m.mass, m.link, np.append(m.pos, 1.0)) for m in arm.masses if m.link >= link]
    best = np.zeros(2)
    for _ in range(n):
        q = rng.uniform(arm.lower, arm.upper)
        Lq = arm.link_frames(q)
        T = lambda k: Lq[k] @ np.linalg.inv(L0[k])
        R = T(link)
        r0, nrm = (R @ np.append(root, 1.0))[:3], R[:3, :3] @ np.asarray(normal, float)
        M = np.zeros(3)
        for m, k, p in lumps:
            M += np.cross((T(k) @ p)[:3] - r0, [0, 0, -m * G])
        M += np.cross(arm.fk(q)[:3, 3] - r0, [0, 0, -PAYLOAD * G])
        out_of_plane = np.linalg.norm(M - (M @ nrm) * nrm)          # bends the plate across its thickness
        best = np.maximum(best, [abs(M @ nrm), out_of_plane])
    return best


def evaluate(arm=None):
    arm = load_arm() if arm is None else arm
    q_side = np.zeros(arm.n)
    q_side[1] = np.pi / 2                  # arm stretched horizontally (in-plane gravity)
    q_oop = np.zeros(arm.n)
    q_oop[1], q_oop[2] = np.pi / 2, np.pi / 2   # J3 rotated 90 deg: arm plates take gravity out-of-plane
    rows = []
    for name, link, root, normal, sec, l_eff, where in LINKS:
        m_in, m_out = moments(arm, link, root, normal)
        i_out, z_out, _, z_in = section_props(**sec)
        stress = DYN * (m_out * 1e3 / z_out + m_in * 1e3 / z_in)
        _, m_out_h, lever_h = _moment_at(arm, link, root, normal, q_side)
        _, m_out_o, lever_o = _moment_at(arm, link, root, normal, q_oop)
        droop_h = (m_out_h * 1e3 * l_eff) / (E_PETG * i_out) * (lever_h * 1e3)
        droop_o = (m_out_o * 1e3 * l_eff) / (E_PETG * i_out) * (lever_o * 1e3)
        droop_worst = (m_out * 1e3 * l_eff) / (E_PETG * i_out) * (lever_h * 1e3)
        rows.append(dict(name=name, m_in=float(m_in), m_out=float(m_out), stress=float(stress),
                         i_out=float(i_out), deflect_mm=float(droop_worst),
                         droop_h=float(droop_h), droop_o=float(droop_o), sec=sec, where=where))
    return rows


def main():
    rows = evaluate()
    print(f"{'member':20s} {'M in / out (N m)':>17s} {'stress (MPa)':>13s} {'droop (mm)':>11s}  section")
    sum_h = sum_o = 0.0
    for r in rows:
        sec = r["sec"]
        tag = f"{sec['b_out']}x{sec['t']}" + (f"+{sec['nf']}x{sec['tf']}x{sec['hf']}" if sec["nf"] else "")
        ok = "ok" if r["stress"] <= ALLOW else "CHECK"
        print(f"{r['name']:20s} {r['m_in']:7.1f} / {r['m_out']:5.1f}   {r['stress']:9.1f} {ok:>5s}   {r['deflect_mm']:7.2f}    {tag}, {r['where']}")
        sum_h += r["droop_h"]
        sum_o += r["droop_o"]
    print(f"\nEstimated structural TCP droop (E={E_PETG:.0f} MPa, 1 kg): "
          f"J2=90 deg {sum_h:.2f} mm, J2=90/J3=90 deg {sum_o:.2f} mm")
    return [r["name"] for r in rows if r["stress"] > ALLOW]


if __name__ == "__main__":
    main()
