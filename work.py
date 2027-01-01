"""Look for the die, learn where picture points are on the table, and pick the die up."""
import json, math, os, time, numpy as np, cv2
import kin, cammodel
from detect import find_red
DIE = 0.025
CLEAR = 0.006                  # gap between fingertips and table when gripping
CAL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration.json")
BOX = os.environ.get("DICE_BOX", os.path.join(os.path.dirname(CAL), "box.json"))      # last known place of the box


class Worker:
    def __init__(self, arm, table_z=None, say=print, cal=None, fixed=False):
        self.arm, self.say = arm, say
        self.tz = arm.table_z if table_z is None else table_z
        self.look = kin.ik(0.10, 0, self.tz + 0.16, math.radians(80))
        if fixed: self.look = [0, math.radians(-95), math.radians(70), math.radians(50)]    # camera stands by itself: fold the arm out of its view
        self.H = None if cal is None or "H" not in cal else np.array(cal["H"])
        self.fixed = fixed; self.par = None if fixed else cammodel.P0.copy()
        if cal and "par" in cal: self.par = np.array(cal["par"])
        self.learned = cal is not None; self.expect = None; self.last_aim = (0, 0, 0); self.wide = False; self.box = None; self.die_z = self.tz + DIE / 2

    # --- moves -------------------------------------------------------------
    pace = 1.0                     # 1 = first careful speed; real.py raises it

    def go(self, q, speed=0.6, exact=True, via=None):
        """speed in rad/s of the fastest joint"""
        if self.arm.real:
            far = max(abs(a - b) for a, b in zip(q, self.arm.joints()))
            return self.arm.move(q, max(.8 / self.pace, 1.6 * far / speed / self.pace), exact, via)
        far = max(abs(a - b) for a, b in zip(q, self.arm.joints()))
        self.arm.move(q, max(0.8, 1.6 * far / speed))

    def over(self, x, y, h, slow=False, exact=True, pitch=None):
        self.go(self.pose(x, y, h, pitch), 0.25 if slow else 0.6, *(() if not self.arm.real else (exact,)))

    def pose(self, x, y, h, pitch=None):
        if pitch: return kin.ik(x, y, self.tz + h, pitch)
        for up in (0, .002, .004, .006):          # a tilted gripper has a lower corner: lift until it clears
            q = kin.ik_any(x, y, self.tz + h + up)
            if kin.lowest(q) >= self.tz + .003: break
        else: raise ValueError("the fingertips would touch the table")
        return q

    def to_look(self): self.go(self.look)

    # --- seeing --------------------------------------------------------------
    def see(self, tries=None):
        """Median die position over a few pictures, or None."""
        tries = tries or (1 if self.arm.real else 5)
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
        if not self.fixed: return cammodel.locate(self.par, self.arm.joints(), np.array(d["center"]), self.die_z)
        p = self.H @ np.array([*d["center"], 1.0]); return p[0] / p[2], p[1] / p[2]

    def blocked(self, im, q, x, y):
        """Which finger ('left', 'right') would come down on something next to the die, seen from the looking pose.
        None if free, 'hidden' if the gripper itself covers that spot in the picture."""
        hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV); th = math.atan2(y, x); u = np.array([math.cos(th), math.sin(th)]); v = np.array([-u[1], u[0]])
        paper = np.median(hsv[330:500, 400:850, 2])              # brightness and colour strength of the bare table
        plain = np.median(hsv[330:500, 400:850, 1])
        red = cv2.dilate(((hsv[..., 1] > 70) & ((hsv[..., 0] < 12) | (hsv[..., 0] > 166))).astype(np.uint8), np.ones((11, 11)))      # the die itself and its rim
        for side, s in (("left", 1), ("right", -1)):
            hit = tot = hid = 0
            for lat in np.arange(.018, .033, .002):              # where that finger comes down, 6 to 20 mm above the table
                for rad in np.arange(-.014, .0145, .004):
                    for z in (.006, .020):
                        p = cammodel.project(self.par, q, (*(np.array([x, y]) + rad * u + s * lat * v), self.tz + z)); a, b = int(p[0]), int(p[1])
                        if b > 500: hid += 1                 # the finger housings start here
                        elif 0 <= a < im.shape[1] and 0 <= b: h, sa, br = (int(c) for c in hsv[b, a]); tot += 1; hit += ((sa > plain + 18 and br > 40) or br < .4 * paper) and not red[b, a]
            if tot and hit / tot > .10: return side
            if hid > tot * .5: return "hidden"
        return None

    # --- picking -------------------------------------------------------------
    def quiet(self, tries=20):
        """True once nothing (a hand) moves over the table in front of the gripper."""
        if not self.arm.real: return True
        t0 = time.time(); said = False
        while time.time() - t0 < tries:
            self.arm.check()
            p, n = [cv2.GaussianBlur(cv2.cvtColor(self.arm.picture(), cv2.COLOR_BGR2GRAY)[330:540, 330:960], (9, 9), 0).astype(int) for _ in range(2)]
            if (abs(p - n - (p - n).mean()) > 25).mean() < .003: return True      # a change of light over the whole picture is not a hand
            if not said and time.time() - t0 > .8: said = True; self.say("Something is moving in front of the arm, waiting.")
            time.sleep(.1)
        return False

    def aim(self, x, y, h=.080):
        """Stand above the die and correct until it sits right between the fingers. Returns x, y or None."""
        self.over(x, y, h)
        for n in range(5):
            self.expect = (x, y); d = self.see(1 if self.arm.real else 3); self.expect = None
            if not d: return None
            p, q = np.array(self.locate(d)), self.arm.joints(); t = np.array(kin.fk(q)[:2]); u = np.array([math.cos(q[0]), math.sin(q[0])]); v = np.array([-u[1], u[0]])
            dr, dl = float((p - t) @ u), float((p - t) @ v); self.last_aim = (dr, dl, d["angle"])
            if max(abs(dr), abs(dl)) < (.003 if self.arm.real else .002): break
            x, y = t + dr * u + dl * v; self.over(x, y, h, slow=not self.arm.real)
        return float(x), float(y)

    def down(self, x, y, h, start=.055, pitch=None):
        if self.arm.real:                          # one smooth straight line, slowing down at the end
            z0 = kin.fk(self.arm.joints())[2] - self.tz; hs = [z0 + (h - z0) * k / 6 for k in range(1, 7)]
            ps = [self.pose(x, y, v, pitch) for v in hs]; return self.go(ps[-1], .45, True, ps[:-1])
        for up in [u for u in (start, .038, .024, .014) if u > h] + [h]: self.over(x, y, up, slow=True)       # short steps keep it straight

    def grab(self, x, y):
        self.arm.grip(1.12 if self.wide else 1)
        if self.fixed: self.over(x, y, .075)
        else:
            p = self.aim(x, y)
            if p is None: self.say("Lost sight of the die from above."); return False
            x, y = p
        self.down(x, y, CLEAR); ok = self.arm.grip(0); self.over(x, y, .09, exact=False); self.wide = False; return ok

    def put(self, x, y):
        self.over(x, y, .06); self.down(x, y, CLEAR + .002, .038); self.arm.grip(1); self.over(x, y, .038, slow=True); self.over(x, y, .09)

    def drop(self, x=.165, y=0, h=.10):
        """Let the die fall from the air, so nobody knows where and how it lands."""
        self.over(x, y, h, exact=False); self.arm.grip(1); time.sleep(.3)

    def pick(self, tries=2):
        """Pick up the die; if it moved meanwhile or was missed, look again and retry."""
        for n in range(tries):
            if self.pick_once(): return True
            if n + 1 < tries and not self.retry: break
        return False

    def pick_once(self):
        self.retry = False; self.to_look(); d = self.see()
        if not d: self.say("I can't see the red die within reach."); return False
        x, y = self.locate(d); r = math.hypot(x, y)
        if not .11 <= r <= .235: self.say(f"The die is {r*100:.0f} cm from the arm; I can reach 11 to 23 cm."); return False
        self.say(f"Die found {x*100:.1f} cm forward, {abs(y)*100:.1f} cm {'left' if y >= 0 else 'right'}.")
        if not self.fixed:
            d = dict(d, angle=(d["angle"] + math.degrees(math.atan2(y, x)) + 45) % 90 - 45)      # as seen once the arm faces it
            self.wide = abs(d["angle"]) > 25          # corner-on: open wider; the flat fingers turn the die square as they close
        if self.arm.real and not self.fixed:
            side = self.blocked(self.arm.picture(), self.arm.joints(), x, y)
            if side == "hidden":                                  # far to the side: turn to face the die and look again
                t = math.atan2(y, x); q = kin.ik(.10 * math.cos(t), .10 * math.sin(t), self.tz + .175, math.radians(80)); self.go(q); self.expect = (x, y); d = self.see()      # a little higher, clear of the round plate; self.expect = None
                if not d: self.say("Lost sight of the die."); self.retry = True; return False
                x, y = self.locate(d); side = self.blocked(self.arm.picture(), self.arm.joints(), x, y); side = None if side == "hidden" else side
            if side: self.say(f"Something stands right next to the red die, on the arm's {side}. The fingers would hit it. Please move them apart."); return False
        if not self.quiet(): self.say("Still movement in front of the arm, so I'm not going down."); return False
        ok = self.grab(x, y); self.retry = not ok; self.say("Got it." if ok else "I missed it."); return ok

    # --- in a box ----------------------------------------------------------------
    def use_box(self, box, die_height=.016):
        """Work inside a box (box.Box). Every move is checked: below the rim, the hand must have room to all the walls."""
        self.box, self.die_z, self.half = box, self.tz + die_height, .031; t = math.atan2(box.y, box.x)
        self.look = kin.ik(.10 * math.cos(t), .10 * math.sin(t), self.tz + box.H + .108, math.radians(80))
        def clear(q):
            x, y, z, p = kin.fk(q); tip = z - self.tz
            return tip > box.H + .010 or box.hand_room(x, y, tip, self.half, p) > (.002 if self.half > .02 else -.010)
        self.arm.extra = clear

    def throw_box(self):
        """The throw omer liked, aimed at the middle of the box."""
        import toss
        t = math.atan2(self.box.y, self.box.x); r = max(.115, math.hypot(self.box.x, self.box.y) - .050)              # start 5 cm before the middle of the box, wherever it stands
        P = toss.plan(t, **dict(toss.STYLE_BOX, r=r, h=.15 if r > .143 else .178))         # close in, stay above the round plate on the swing back
        self.go(kin.ik(P["r"] * math.cos(t), P["r"] * math.sin(t), self.tz + .185, math.radians(90)), exact=False)
        toss.play_real(self.arm, P, .04); time.sleep(.7)

    def occupied(self, im, q):
        """Share of the box (rim outline, visible part) covered by something coloured or dark that is not the red die: a hand, a sleeve."""
        P = np.array([cammodel.project(self.par, q, (*c, self.tz + self.box.H)) for c in self.box.corners(-.02)]).astype(np.int32); m = np.zeros(im.shape[:2], np.uint8); cv2.fillConvexPoly(m, P, 1); m[505:] = 0
        h = cv2.cvtColor(cv2.GaussianBlur(im, (5, 5), 0), cv2.COLOR_BGR2HSV); die = (h[..., 1] > 120) & ((h[..., 0] < 8) | (h[..., 0] > 170)); blue = (h[..., 0] > 80) & (h[..., 0] < 110)
        odd = ((h[..., 1] > 45) | (h[..., 2] < 90)) & ~die & ~blue & (m > 0); return float(cv2.erode(odd.astype(np.uint8), np.ones((5, 5))).sum() / max(m.sum(), 1))

    def see_still(self, wait=6):
        """The die once it has stopped rolling."""
        t = time.time(); old = None
        while time.time() - t < wait:
            self.arm.check()
            d = self.see()
            if d and old and math.dist(d["center"], old["center"]) < 1.5: return d
            old = d; time.sleep(.12)
        return old

    def box_free(self, wait=25):
        t = time.time(); said = False
        while time.time() - t < wait:
            self.arm.check()
            if self.quiet(2) and self.occupied(self.arm.picture(), self.arm.joints()) < .03: return True
            if not said: said = True; self.say("There is a hand or something else in the box, waiting.")
            time.sleep(.3)
        return False

    def tilts(self, x, y, h):
        """Hand tilts (90 = straight down) that reach x, y both at height h and above the rim."""
        out = []
        for p in (90, 80, 70, 60):
            try: [kin.ik(x, y, self.tz + v, math.radians(p)) for v in (h - .004, self.box.H + .024)]; out.append(p)
            except ValueError: pass
        return out or [90]

    def drag(self, x, y, press=.0035):
        """The die is too close to a wall for the open fingers: close them, touch its top lightly and pull it towards the middle."""
        b, a = self.box, self.arm; over = b.H + .024; top = self.die_z - self.tz + DIE / 2; self.half = .010
        try:
            c = np.array([b.x, b.y]) - [x, y]; x, y = np.array([x, y]) + c / np.linalg.norm(c) * .0115          # touch it a little on the inner side
            room, pitch = max((b.hand_room(x, y, top, self.half, math.radians(p)), -abs(p - 90)) for p in self.tilts(x, y, top)); pitch = math.radians(90 + pitch)
            if room < -.008: self.say(f"Even the closed fingers don't fit there ({room*1000:.0f} mm). Move the die, or slide the box onto the green outline."); return False
            m = np.array([b.x, b.y]) - [x, y]; far = float(np.linalg.norm(m)); go = min(.055, far); tx, ty = np.array([x, y]) + m / far * go
            self.say(f"Too close to a wall. Pulling the die {go*1000:.0f} mm towards the middle, hand tilted {90-math.degrees(pitch):.0f} deg."); a.grip(0)
            if not self.quiet(): self.say("Something keeps moving, not going down."); return False
            pace, self.pace = self.pace, 1.0; self.over(x, y, over, pitch=pitch); self.down(x, y, top - press, pitch=pitch)
            pts = [self.pose(x + k / 6 * (tx - x), y + k / 6 * (ty - y), top - press, pitch) for k in range(1, 7)]; self.go(pts[-1], .4, True, pts[:-1])
            self.down(tx, ty, over, pitch=pitch); self.pace = pace; return True
        finally: self.half = .031; a.grip(1)

    def pick_box(self, grip_at=.014, nudges=2):
        b, a = self.box, self.arm; over = b.H + .024
        self.to_look()
        if not self.box_free(): self.say("The box isn't free, not going in."); return False
        d = self.see_still(); from box import refine
        n, s, mm = refine(b, a.picture(), a.joints(), self.par, self.tz, self.locate(d) if d else None)
        if mm > 2: self.say(f"The box moved {mm:.0f} mm.")
        if mm > 35: self.say("The box is not where I expect it. Slide it onto the green outline in the picture."); return False
        self.use_box(n, self.die_z - self.tz); b = self.box; json.dump(dict(box=[b.x, b.y, b.th, b.L, b.W]), open(BOX, "w"))
        if not d: self.say("I can't see the red die in the box."); return False
        x, y = self.locate(d); a.grip(1); p = self.aim(x, y, over)
        if p is None:
            self.say("Lost sight of the die from above, looking again."); return nudges > 0 and self.pick_box(nudges=nudges - 1)
        x, y = p; best = [(b.hand_room(x, y, g, self.half, math.radians(p)), g, p) for g in (grip_at, .019) for p in self.tilts(x, y, g)]
        room, grip_at, p = next((c for c in best if c[0] > .005), max(best)); pitch = None if p == 90 else math.radians(p)
        self.say(f"Die {x*1000:.0f} mm ahead, {abs(y)*1000:.0f} mm {'left' if y >= 0 else 'right'}; room to the walls {room*1000:.0f} mm, tips at {grip_at*1000:.0f} mm, tilt {90-p}.")
        if room < .004:
            if nudges <= 0: self.say("Not enough room to the walls, not going down."); return False
            return self.drag(x, y) and self.pick_box(nudges=nudges - 1)
        if not self.quiet(): self.say("Something keeps moving, not going down."); return False
        if pitch: self.over(x, y, over, pitch=pitch)
        if abs(self.last_aim[2]) > 25 and self.box.hand_room(x, y, grip_at, .034, pitch or math.pi / 2) > .004: a.grip(1.12)      # corner-on: open wider
        self.down(x, y, grip_at, pitch=pitch); ok = a.grip(0); self.down(x, y, over, pitch=pitch); self.say("Got it." if ok else "I missed it.")
        if not ok and nudges > 0: self.say("Trying again; the squeeze usually turns the die to an easier angle."); return self.pick_box(nudges=nudges - 1)
        return ok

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
