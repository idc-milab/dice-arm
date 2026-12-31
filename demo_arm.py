"""Pretend motors and camera for trying the page and testing it: the real movement code runs, only the last step to the motors is replaced."""
import json, math, os, tempfile, time
# its own box, so that trying the page never changes the real arm's box.json
os.environ["DICE_BOX"] = os.path.join(tempfile.mkdtemp(), "box.json"); PLACE = [.176, -.079, math.radians(67), .190, .172]
json.dump(dict(box=PLACE), open(os.environ["DICE_BOX"], "w"))
import cv2, numpy as np
import cammodel, kin, realarm
from realarm import RealArm, IDS, GRIP, TORQUE, PRES, GOAL, ticks, angle
from work import Worker, CAL
DIE = [.186, -.098]                                    # where the pretend die lies; None while it is held


class DemoArm(RealArm):
    def __init__(self):
        self.table_z = -.133; self.cancel = False; self.sag = [0.0] * 4; self.extra = None; self.limit = 1000; self.grip_closed, self.grip_open = 1386, 1850; self.turns = [0] * 4; self.port = None
        self.t = ticks([math.radians(v) for v in (0, -102, 80, 46)]); self.g = 1791; self.on = False; self.goal = self.joints(); self.held = False
    def rd(self, i, a, n): return (self.g if i == GRIP else self.t[IDS.index(i)]) if a == PRES else int(self.on) if a == TORQUE else 0
    def wr(self, i, a, n, v):
        if a == TORQUE: self.on = bool(v)
        if i == GRIP and a == GOAL:
            x, y, z, _ = kin.fk(self.joints())
            if v < 1600 and DIE[0] is not None and math.hypot(x - DIE[0], y - DIE[1]) < .012 and z + .133 < .035: self.held = True; DIE[0] = None
            if v > 1700 and self.held: self.held = False; DIE[:] = [x + .03 * math.cos(self.joints()[0]), y + .03 * math.sin(self.joints()[0])]
            self.g = max(v, 1500) if self.held else v
    def _send(self, q): self.t = ticks(q)
    def _state(self): return [(0, angle(j, x)) for j, x in enumerate(self.t)]


class DemoCamera:
    def __init__(self, arm): self.a = arm; self.par = np.array(json.load(open(CAL))["par"]); self.box = PLACE
    def picture(self):
        from box import Box
        im = np.full((972, 1296, 3), 238, np.uint8); q = self.a.joints(); time.sleep(.05)
        try:
            K = Box(*self.box).corners()
            cv2.polylines(im, [np.concatenate([cammodel.project_many(self.par, q, [(*(A + k * (B - A)), -.041) for k in np.linspace(0, 1, 20)]) for A, B in zip(K, np.roll(K, -1, 0))]).astype(int)], True, (120, 120, 120), 2)
            if DIE[0] is not None:
                P = [cammodel.project(self.par, q, (DIE[0] + i, DIE[1] + j, -.133 + k)) for i in (-.0125, .0125) for j in (-.0125, .0125) for k in (.003, .028)]; cv2.fillConvexPoly(im, cv2.convexHull(np.float32(P)).astype(int), (40, 40, 215))
        except (ValueError, FloatingPointError, OverflowError): pass
        return im


SPEED = 1.8             # like the real arm; the test raises it
ARM = DemoArm()


def make(what):
    if what == "camera": return DemoCamera(ARM)
    ARM.on = True; ARM.goal = ARM.joints(); w = Worker(ARM, cal=json.load(open(CAL))); w.pace = SPEED; return w
