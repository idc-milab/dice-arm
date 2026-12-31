"""Pick, let the die fall from the air, find it again from scratch, N times. throw_test.py N"""
import sys, cv2, os
from real import *
w = connect(); a = w.arm; out = os.environ.get("OUT"); a.grip(1); res = []
def look(name):
    w.to_look()
    for _ in range(40):                       # wait for a still table with the die in reach
        if w.quiet() and (d := w.see()) and .11 <= math.hypot(*w.locate(d)) <= .235: break
        time.sleep(.5)
    cv2.imwrite(f"{out}/{name}.jpg", a.picture()); return d
for n in range(int(sys.argv[1]) + 1):
    t0 = time.time(); d = look(f"thr{n}"); p = w.locate(d) if d else None
    s = f"at {p[0]*100:.1f},{p[1]*100:.1f} cm" if p else "not in reach"
    if not p or not .11 <= math.hypot(*p) <= .235: print(f"{n}: die {s}, cannot reach", flush=True); break
    ok = w.pick(); cv2.imwrite(f"{out}/got{n}.jpg", a.picture()); res.append(ok)
    print(f"{n}: die {s}, angle above {w.last_aim[2]:.0f} deg -> {'PICKED' if ok else 'MISSED'} grip {s32(a.rd(GRIP, PRES, 4))} {time.time()-t0:.0f}s", flush=True)
    if not ok: break
    if n < int(sys.argv[1]): w.drop()
print("RESULT", sum(res), "of", len(res), "hottest", max(a.rd(i, TEMP, 1) for i in IDS+[GRIP]), "C", flush=True)
