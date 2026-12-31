"""Arm holding, calibration_first.json known: open, go over the die, down, close, lift. Pictures on the way. first_pick.py PORT OUTDIR [grip height mm]"""
import sys, math, json, numpy as np, cv2
from realarm import *; from picam import PiCamera; import kin; from work import Worker
a = RealArm(sys.argv[1]); cam = PiCamera(); a.picture = cam.picture; w = Worker(a); assert a.rd(12, TORQUE, 1) == 1; a.goal = a.joints()
C = json.load(open("calibration_first.json")); w.par = np.array(C["par"]); h = float(sys.argv[3]) / 1000 if len(sys.argv) > 3 else .010
def snap(n): cv2.imwrite(f"{sys.argv[2]}/pick_{n}.jpg", a.picture())
def where(t): q = a.joints(); f = kin.fk(q); print(t, "tips at", [round(1000 * v) for v in f[:2]], f"{1000*(f[2]-w.tz):.0f} mm above table, pitch {math.degrees(f[3]):.0f}, currents", [round(c) for c in a.currents()], flush=True)
w.to_look(); r = [w.see() for _ in range(1)][0]; assert r, "die not seen"
x, y = w.locate(r); print("die now", round(x * 1000), round(y * 1000))
# turn to face it and look again: least error when it is straight ahead
q = list(w.look); q[0] = math.atan2(y, x); w.go(q); r = w.see(); assert r, "die not seen"; x, y = w.locate(r); print("facing it", round(x * 1000), round(y * 1000), "turned", round(r["angle"]), "deg"); snap("look")
assert .10 < math.hypot(x, y) < .235, "out of reach"
for _ in range(20):                                            # nobody's hand moving over the table
    p, n = [cv2.GaussianBlur(cv2.cvtColor(a.picture(), cv2.COLOR_BGR2GRAY)[330:540, 330:960], (9, 9), 0).astype(int) for _ in range(2)]
    if (abs(p - n) > 25).mean() < .003: break
    print("something is moving, waiting", flush=True); time.sleep(1)
else: raise SystemExit("still movement in front of the arm, not going down")
a.wr(GRIP, GOAL_I, 2, int(650 / MA)); w.arm.grip(1); w.over(x, y, .065); where("over"); snap("over")
w.over(x, y, h, slow=True); where("down"); snap("down")
ok = a.grip(0); print("held" if ok else "nothing held", "gripper at", s32(a.rd(GRIP, PRES, 4)), "push", round(s16(a.rd(GRIP, PRES_I, 2)) * MA), "mA"); snap("closed")
w.over(x, y, .09); where("lifted"); snap("lifted")
print("still held" if s32(a.rd(GRIP, PRES, 4)) > a.grip_closed + 80 else "dropped or empty", s32(a.rd(GRIP, PRES, 4)))
