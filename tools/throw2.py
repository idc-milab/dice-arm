"""The die is in the grip (or on the table). Throw it, see where it lands, pick it up again. throw2.py turn_deg key=value ..."""
from real import *; import toss, cv2, os
w = connect(); a = w.arm; kw = {k: float(v) for k, v in (x.split("=") for x in sys.argv[2:])}; lag = kw.pop("lag", .04)
g = s32(a.rd(GRIP, PRES, 4))
if not a.grip_closed + 46 < g < a.grip_open - 60 or a.rd(GRIP, TORQUE, 1) == 0:
    if not w.pick(): raise SystemExit("no pick")
P = toss.plan(math.radians(float(sys.argv[1])), **kw); print(f"plan: {P['speed']:.2f} m/s, lands about {math.hypot(*P['land'])*1000:.0f} mm out, fastest joint {P['fast']:.1f} rad/s", flush=True)
a.wr(GRIP, GOAL_I, 2, int(650 / MA)); w.over(.14 * math.cos(math.radians(float(sys.argv[1]))), .14 * math.sin(math.radians(float(sys.argv[1]))), .12, exact=False)
log, opened = toss.play_real(a, P, lag)
pit = [(t, math.degrees(sum(p[1:])), math.degrees(sum(q[1:]))) for t, p, q in log]
beh = max(abs(m - c) for _, m, c in pit); i = min(range(len(pit)), key=lambda k: abs(pit[k][0] - P["let"])); v = (pit[min(i + 3, len(pit) - 1)][1] - pit[max(0, i - 3)][1]) / (pit[min(i + 3, len(pit) - 1)][0] - pit[max(0, i - 3)][0])
print(f"{len(log)} samples; hand angle at release {pit[i][1]:.0f} deg (planned {pit[i][2]:.0f}), turning {abs(v):.0f} deg/s, most behind {beh:.0f} deg, reached {min(m for _, m, _ in pit):.0f}", flush=True)
time.sleep(.6); w.to_look(); im = a.picture(); cv2.imwrite(os.environ.get("OUT", "/tmp") + "/thrown.jpg", im); d = w.see()
if d: p = w.locate(d); print(f"landed {math.hypot(*p)*1000:.0f} mm out, {math.degrees(math.atan2(p[1], p[0])):.0f} deg", flush=True)
else: print("the die is out of the arm's reach"); raise SystemExit
print("picked it up again" if w.pick() else "missed")
