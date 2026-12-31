"""The arm is holding. Look at the still die from several poses, then work out the camera and the die's exact place. look_around.py PORT OUTDIR"""
import sys, math, json, numpy as np, cv2
from realarm import *; from picam import PiCamera; import cammodel, kin; from work import Worker, DIE
a = RealArm(sys.argv[1]); cam = PiCamera(); a.picture = cam.picture; w = Worker(a); assert a.rd(12, TORQUE, 1) == 1; a.goal = a.joints()
z = w.tz + DIE / 2; d = w.see(); x, y = w.locate(d); t0 = math.atan2(y, x); print("first guess", round(x, 3), round(y, 3))
V = []
for n, (dt, r, h, p) in enumerate([(0, .10, .16, 80), (.3, .10, .16, 80), (-.3, .10, .16, 80), (0, .09, .20, 80), (.2, .09, .20, 70), (-.2, .13, .20, 80), (0, .10, .16, 65), (.15, .12, .13, 88), (-.15, .08, .22, 88)]):
    try: q = kin.ik(r * math.cos(t0 + dt), r * math.sin(t0 + dt), w.tz + h, math.radians(p)); assert kin.safe(q, w.tz)
    except (ValueError, AssertionError) as e: print("skip", n, e); continue
    w.go(q, .5); w.expect = (x, y); d = w.see(); w.expect = None
    im = a.picture(); cv2.imwrite(f"{sys.argv[2]}/around{n}.jpg", im); j = a.joints()
    if d is None: print(n, "die not seen"); continue
    V.append((j, np.array(d["center"]))); print(n, [round(math.degrees(v), 1) for v in j], [round(c) for c in d["center"]], "says", [round(1000 * c) for c in w.locate(d)])
par, xy, e, s = cammodel.fit_still(V, z, start=(x, y))
print("camera", par.round(3).tolist()); print("die at", (xy * 1000).round(1), "mm, uncertainty", (s * 1000).round(1), "pixel errors", np.round(e, 1))
json.dump(dict(par=par.tolist(), table_z=w.tz, die=xy.tolist(), views=[(q, uv.tolist()) for q, uv in V]), open("calibration_first.json", "w"))
