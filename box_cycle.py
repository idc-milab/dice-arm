"""The die is in the grip: throw it into the box and try to pick it up again, N times. box_cycle.py OUTDIR N"""
import json, cv2
from real import *; from box import Box
B = json.load(open("box.json")); w = connect(); a = w.arm; out = sys.argv[1]; w.use_box(Box(*B["box"]), .016)
first = not a.grip_closed + 46 < s32(a.rd(GRIP, PRES, 4)) < a.grip_open - 60
if first and not w.pick_box(): raise SystemExit('no pick to start with')
for n in range(int(sys.argv[2])):
    try:
        w.quiet(); t = time.time(); w.throw_box(); w.to_look(); im = a.picture(); cv2.imwrite(f"{out}/bt{n}.jpg", im); d = w.see_still(); p = w.locate(d) if d else None
        inside = p and w.box.room([p]) > 0; print(f"{n}: thrown, die {'IN the box' if inside else 'NOT seen in the box'}", p and [round(1000 * v) for v in p], flush=True)
        if not inside: break
        ok = w.pick_box(); print(f"{n}: {'picked' if ok else 'not picked'} grip {s32(a.rd(GRIP, PRES, 4))}, whole round {time.time()-t:.0f}s", flush=True)
        cv2.imwrite(f"{out}/bg{n}.jpg", a.picture())
        if not ok: break
    except (ArmStopped, ValueError) as e: print("STOPPED:", e, "tip", round(1000 * (kin.fk(a.joints())[2] - w.tz))); break
