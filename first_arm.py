"""First movement of the arm itself: hold where it rests, raise joint 2 by a few degrees, come back, and let go in the same resting pose.
first_arm.py PORT DEGREES"""
import sys, math, time
from realarm import RealArm, IDS, GRIP, TORQUE
a = RealArm(sys.argv[1]); up = math.radians(float(sys.argv[2])); assert 0 < up <= math.radians(30)
rest = a.joints(); print("resting at", [round(math.degrees(v)) for v in rest])
want = [math.radians(v) for v in (0, -105, 80, 44)]
assert all(abs(x - y) < math.radians(12) for x, y in list(zip(rest, want))[1:]), "not in the known resting pose, not starting"
back = False
try:
    a.hold(limit_mA=700); print("holding, currents mA", [round(c) for c in a.currents()])
    q = list(rest); q[1] += up; a.move(q, 4)
    print("raised to", [round(math.degrees(v)) for v in a.joints()], "currents mA", [round(c) for c in a.currents()]); time.sleep(1.5)
    a.move(rest, 4); back = True
finally:
    j = a.joints()
    if back and max(abs(x - y) for x, y in zip(j, rest)) < math.radians(4):
        for i in IDS + [GRIP]: a.wr(i, TORQUE, 1, 0)
        print("back at rest and loose")
    else: print("STOPPED, still holding at", [round(math.degrees(v)) for v in j])
