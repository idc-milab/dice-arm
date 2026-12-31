"""Pick the die from wherever it lies; then put it down in different places (r,angle) and pick it up again each time."""
import sys, math, time, cv2, os
from real import *
w = connect(); a = w.arm; good = 0; out = os.environ.get("OUT")


def one(name):
    t0 = time.time(); ok = w.pick(); g = s32(a.rd(GRIP, PRES, 4))
    if out: cv2.imwrite(f"{out}/rep_{name}.jpg", a.picture())
    print(f"{name}: {'picked' if ok else 'MISSED'}, grip {g}, die angle when above {w.last_aim[2]:.0f} deg, {time.time()-t0:.0f}s", flush=True); return ok


if os.environ.get("FIRST") and not one("first"): raise SystemExit("first pick failed")
for n, p in enumerate(sys.argv[1:]):
    r, t = map(float, p.split(",")); t = math.radians(t)
    if not w.quiet(): print("movement near the arm, stopping"); break
    w.put(r * math.cos(t), r * math.sin(t))
    if not one(str(n + 1)): break
    good += 1
print(f"RESULT {good}/{len(sys.argv)-1}; hottest motor {max(a.rd(i, TEMP, 1) for i in IDS+[GRIP])} C")
