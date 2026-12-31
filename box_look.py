"""Look at the box from several poses well above its rim and save the pictures with the joint angles. No going down. box_look.py OUTDIR"""
import json, cv2
from real import *
w = connect(); a = w.arm; w.pace = 1.3; out = sys.argv[1]; V = []; rim = .092
im = a.picture(); cv2.imwrite(f"{out}/bx_now.jpg", im)
w.go(kin.ik(.10, 0, w.tz + .20, math.radians(88)))                    # straight up first
for n, (r, t, h, p) in enumerate([(.10, 0, .20, 80), (.08, 0, .24, 88), (.09, -25, .22, 80), (.09, 20, .22, 80), (.13, -8, .24, 100)]):
    t = math.radians(t)
    try: q = kin.ik(r * math.cos(t), r * math.sin(t), w.tz + h, math.radians(p)); assert kin.safe(q, w.tz) and kin.lowest(q) > w.tz + rim + .03
    except (ValueError, AssertionError) as e: print("skip", n, e); continue
    w.go(q); im = a.picture(); cv2.imwrite(f"{out}/bx{n}.jpg", im); d = w.see(); V.append((a.joints(), f"bx{n}.jpg", list(d["center"]) if d else None)); print(n, [round(math.degrees(v), 1) for v in V[-1][0]], "die", d and [round(c) for c in d["center"]], flush=True)
json.dump(V, open("box_views.json", "w"))
