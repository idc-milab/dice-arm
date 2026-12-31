"""Arm holding, die still. Collect views from many heights and tilts into views.json. look_more.py PORT OUTDIR"""
import sys, math, json, numpy as np, cv2
from realarm import *; from picam import PiCamera; import kin; from work import Worker
a = RealArm(sys.argv[1]); cam = PiCamera(); a.picture = cam.picture; w = Worker(a); assert a.rd(12, TORQUE, 1) == 1; a.goal = a.joints(); [a.wr(i, GOAL_I, 2, int(a.limit / MA)) for i in IDS]
w.par = np.array(json.load(open("calibration_first.json"))["par"]); w.to_look(); d = w.see(); assert d, "die not seen"; x, y = w.locate(d); r0, t0 = math.hypot(x, y) - .012, math.atan2(y, x); print("die about", round(x*1000), round(y*1000), "angle", round(d["angle"]), flush=True)
V = []
for n, (dr, dt, h, p) in enumerate([(-.09, 0, .16, 80), (-.02, .06, .075, 90), (0, -.05, .12, 90), (-.04, .1, .12, 75), (-.05, -.1, .16, 90), (-.08, .1, .20, 90), (-.03, 0, .09, 75), (-.06, -.15, .12, 65), (-.09, .2, .12, 85), (-.01, 0, .10, 97)]):
    try: q = kin.ik((r0 + dr) * math.cos(t0 + dt), (r0 + dr) * math.sin(t0 + dt), w.tz + h, math.radians(p)); assert kin.safe(q, w.tz)
    except (ValueError, AssertionError) as e: print("skip", n, e); continue
    w.go(q, .7); w.expect = (x, y); d = w.see(3); w.expect = None; cv2.imwrite(f"{sys.argv[2]}/more{n}.jpg", a.picture())
    if d is None: print(n, "not seen"); continue
    V.append((a.joints(), list(d["center"]))); print(n, [round(c) for c in d["center"]], [round(1000 * c) for c in w.locate(d)], flush=True)
json.dump(V, open("views.json", "w"))
