"""A natural-looking throw: a small swing back, then a flick of the wrist, with the fingers opening on the way.
plan() gives the joint path; play_real / play_sim run it."""
import math, time, numpy as np
import kin

# where the hand is and how it swings; pitch 90 = fingers straight down, smaller = fingers swinging forward and up
STYLE = dict(r=.085, h=.18, back=106, end=60, release=85, t_back=.5, t_flick=.60, lean=.10)      # the throw omer liked, 31.12; fully back the fingers pass 8 mm from the shoulder (simulation), so no more lean back from here
STYLE_PRINTER = dict(STYLE, r=.155)      # same throw 7 cm further out: with the printer mounted STYLE would hit it. Simulation only, printer place from the design file
STYLE_BOX = dict(STYLE, r=.140, h=.15, release=85)      # omer: lower and further from the body. Start 15 mm before the middle of the box: 21 mm or more to the far rim even if the fingers open 30 ms late (calculated)


def ease(u): return u**3 * (10 - 15 * u + 6 * u * u)
def ease_v(u): return 30 * u * u * (1 - u)**2


def plan(turn=0.0, dt=.01, **kw):
    """turn = direction of the throw (rad, base joint). Returns times, poses, the moment to let go, and the die's speed then."""
    s = {**STYLE, **kw}; wrist = kin.ik(s["r"], 0, -.133 + s["h"], math.radians(90))     # hand hanging down, ready
    ready = [turn, *wrist[1:]]
    def pose(p, k):                                                                    # p = pitch, k = 0..1 how far the arm leans into it
        q2 = ready[1] + s["lean"] * k; q3 = ready[2] - .3 * s["lean"] * k
        return [turn, q2, q3, math.radians(p) - q2 - q3]
    T, Q = [], []
    nb, nf, na = int(s["t_back"] / dt), int(s["t_flick"] / dt), int(.25 / dt)
    for i in range(nb + 1): u = ease(i / nb); T.append(i * dt); Q.append(pose(90 + (s["back"] - 90) * u, -.5 * u))
    let = None
    for i in range(1, nf + 1):
        u = ease(i / nf); p = s["back"] + (s["end"] - s["back"]) * u; T.append((nb + i) * dt); Q.append(pose(p, -.5 + 1.5 * u))
        if let is None and p <= s["release"]: let = T[-1]; k = len(T) - 1
    for i in range(1, na + 1): T.append((nb + nf + i) * dt); Q.append(Q[-1])
    a, b = np.array(kin.fk(Q[k - 1])[:3]), np.array(kin.fk(Q[min(k + 1, len(Q) - 1)])[:3]); v = (b - a) / (2 * dt); p = kin.fk(Q[k])
    fall = (v[2] + math.sqrt(max(0, v[2]**2 + 2 * 9.81 * (p[2] + .133 - .0125)))) / 9.81
    land = np.array(p[:2]) + v[:2] * fall
    fast = max(abs(x - y) / dt for A, B in zip(Q, Q[1:]) for x, y in zip(A, B))
    return dict(r=s["r"], t=T, q=Q, let=let, speed=float(np.linalg.norm(v)), v=v, land=land, height=p[2] + .133, fast=fast, ready=ready)


def play_sim(arm, P, lag=0.0):
    for t, q in zip(P["t"], P["q"]):
        arm.d.ctrl[:4] = q
        if t >= P["let"] - lag: arm.d.ctrl[4] = .019
        arm._run(.01)
        for _ in (0,): arm._touch()


def play_real(arm, P, lag=.06):
    """Stream the throw to the motors. lag = time from the open command until the die is free. Returns a log."""
    from realarm import GRIP, GOAL, GOAL_I, MA, PRES, ArmStopped, s32
    for q in P["q"]:
        if not kin.safe(q, arm.table_z) or any(not lo <= v <= hi for v, (lo, hi) in zip(q, kin.LIMITS)): raise ValueError("this throw would touch the plate, the table or a joint limit")
    arm.move(P["ready"], .8); time.sleep(.15); sag = arm.sag; log = []; opened = None; t0 = time.monotonic(); lost = 0
    for t, q in zip(P["t"], P["q"]):
        w = t0 + t - time.monotonic()
        if w > 0: time.sleep(w)
        elif w < -.03: continue                                      # late: skip to the current moment
        arm.goal = list(q); arm._send([g + s for g, s in zip(q, sag)])
        if opened is None and t >= P["let"] - lag:
            arm.wr(GRIP, GOAL, 4, arm.grip_open); opened = time.monotonic() - t0
        st = arm._state(); lost = lost + 1 if st is None else 0
        if st:
            log.append((time.monotonic() - t0, [p for _, p in st], list(q)))
            if max(abs(p - g) for (_, p), g in zip(st, q)) > math.radians(45): arm.stop(); raise ArmStopped("the throw was blocked")
        if lost > 5: arm.stop(); raise ArmStopped("lost contact with the motors")
    arm._settle(list(P["q"][-1]), False); return log, opened
