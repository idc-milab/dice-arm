"""Look for the die, learn where picture points are on the table, and pick the die up."""
import json, math, os, numpy as np, cv2
import kin, cammodel
from detect import find_red
DIE = 0.025
CLEAR = 0.006                  # gap between fingertips and table when gripping
CAL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")


class Worker:
    def __init__(self, arm, table_z=None, say=print, cal=None, fixed=False):
        self.arm, self.say = arm, say
        self.tz = arm.table_z if table_z is None else table_z
        self.look = kin.ik(0.10, 0, self.tz + 0.16, math.radians(80))
        if fixed: self.look = [0, math.radians(-95), math.radians(70), math.radians(50)]    # camera stands by itself: fold the arm out of its view
        self.H = None if cal is None or "H" not in cal else np.array(cal["H"])
        self.fixed = fixed; self.par = None if fixed else cammodel.P0.copy()
        if cal and "par" in cal: self.par = np.array(cal["par"])
        self.learned = cal is not None; self.expect = None

    # --- moves -------------------------------------------------------------
    def go(self, q, speed=0.6):
        """speed in rad/s of the fastest joint"""
        far = max(abs(a - b) for a, b in zip(q, self.arm.joints()))
        self.arm.move(q, max(0.8, 1.6 * far / speed))

    def over(self, x, y, h, slow=False):
        for up in (0, .002, .004, .006):          # a tilted gripper has a lower corner: lift until it clears
            q = kin.ik_any(x, y, self.tz + h + up)
            if kin.lowest(q) >= self.tz + .003: break
        else: raise ValueError("the fingertips would touch the table")
        self.go(q, 0.25 if slow else 0.6)

    def to_look(self): self.go(self.look)

    # --- seeing --------------------------------------------------------------
    def see(self, tries=5):
        """Median die position over a few pictures, or None."""
        ds = [d for d in (find_red(self.arm.picture(), ok=self.on_table) for _ in range(tries)) if d]
        if len(ds) < (tries + 1) // 2: return None
        u, v = np.median([d["center"] for d in ds], axis=0)
        d = dict(ds[-1]); d["center"] = (float(u), float(v)); return d

    def on_table(self, u, v):
        """Only believe a die within the arm's reach: there are red chairs all around."""
        if self.fixed and self.H is None: return True
        p = self.locate({"center": (u, v)})
        if p is None or p[0] < .03 or math.hypot(*p) > .30: return False
        return self.expect is None or math.dist(p, self.expect) < .05       # while learning we know where it was put

    def locate(self, d):
        if not self.fixed: return cammodel.locate(self.par, self.arm.joints(), np.array(d["center"]), self.tz + DIE / 2)
        p = self.H @ np.array([*d["center"], 1.0]); return p[0] / p[2], p[1] / p[2]

    # --- picking -------------------------------------------------------------
    def grab(self, x, y):
        self.arm.grip(1); self.over(x, y, .065); self.over(x, y, CLEAR, slow=True)
        ok = self.arm.grip(0); self.over(x, y, .09); return ok

    def put(self, x, y):
        self.over(x, y, .06); self.over(x, y, CLEAR + .001, slow=True); self.arm.grip(1); self.over(x, y, .075, slow=True)

    def pick(self):
        self.to_look(); d = self.see()
        if not d: self.say("I can't see the red die."); return False
        p = self.locate(d)
        x, y = p; r = math.hypot(x, y)
        if not .10 <= r <= .235: self.say(f"The die is {r*100:.0f} cm from the arm; I can reach 10 to 23 cm."); return False
        self.say(f"Die found {x*100:.1f} cm forward, {abs(y)*100:.1f} cm {'left' if y >= 0 else 'right'}.")
        ok = self.grab(x, y)
        self.say("Got it." if ok else "I missed it."); return ok

    # --- learning the camera ----------------------------------------------------
    def calibrate(self, points):
        """The die is already held. Put it at known places, look at each one, and fit picture -> table."""
        uv, xy, seen = [], [], []
        for x, y in points:
            self.put(x, y); self.to_look(); self.expect = (x, y); d = self.see(); self.expect = None
            if d and not d["cut"]:
                uv.append(d["center"]); xy.append((x, y)); seen.append((self.arm.joints(), (x, y, self.tz + DIE / 2), np.array(d["center"])))
            else: self.say(f"point {x:.2f},{y:.2f} not visible")
            if not self.grab(x, y): self.say("lost the die while learning"); return None
        if len(uv) < 6: self.say("too few points"); return None
        if self.fixed:
            self.H, _ = cv2.findHomography(np.float64(uv), np.float64(xy), 0)
            e = [math.dist(self.locate({"center": p}), q) for p, q in zip(uv, xy)]; out = dict(H=self.H.tolist())
        else:
            self.par, e = cammodel.fit(seen); out = dict(par=self.par.tolist())
        self.learned = True
        self.say(f"learned from {len(uv)} places, error {np.mean(e)*1000:.1f} mm mean, {max(e)*1000:.1f} mm worst")
        return dict(out, table_z=self.tz, points=len(uv), worst_mm=max(e) * 1000)

    @staticmethod
    def grid(): return [(r * math.cos(t), r * math.sin(t)) for r in (.14, .175, .21) for t in (-.25, 0, .25)]
