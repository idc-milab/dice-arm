"""Hold, move slowly to the pose where the camera looks at the table, take a picture, then stay there holding. go_look.py PORT OUT.jpg [q1 degrees]"""
import sys, math, time, statistics as st, cv2
from realarm import *; from picam import PiCamera; from work import Worker
a = RealArm(sys.argv[1]); cam = PiCamera(); a.picture = cam.picture; w = Worker(a)
print("from", [round(math.degrees(v)) for v in a.joints()])
q = list(w.look); q[0] = math.radians(float(sys.argv[3])) if len(sys.argv) > 3 else a.joints()[0]
if a.rd(12, TORQUE, 1) == 0: a.hold(limit_mA=700)
else: a.limit = 700; a.goal = a.joints()
far = max(abs(x - y) for x, y in zip(q, a.goal)); a.move(q, max(1.5, 1.6 * far / .4))
j, s = [], []
for _ in range(60): x = a._state(); j.append([p for _, p in x]); s.append([c for c, _ in x])
print("at", [round(math.degrees(v), 1) for v in a.joints()], "wanted", [round(math.degrees(v), 1) for v in q])
for k in range(4): print(f" joint {k+1}: shake {math.degrees(max(r[k] for r in j)-min(r[k] for r in j)):.2f} deg, current {st.mean(r[k] for r in s):.0f} +- {st.pstdev([r[k] for r in s]):.0f} mA")
im = a.picture(); cv2.imwrite(sys.argv[2], im); d = w.see(); print("die", d and d["center"], d and w.locate(d))
