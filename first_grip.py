"""First movement: only the gripper motor, slowly and weakly, then it is loose again. first_grip.py PORT"""
import sys, time
from realarm import RealArm, GRIP, IDS, TORQUE, MODE, GOAL, GOAL_I, P_VEL, P_ACC, PRES, PRES_I, HWERR, s16, s32, MA
a = RealArm(sys.argv[1])
assert all(a.rd(i, TORQUE, 1) == 0 for i in IDS), "an arm joint is holding, not starting"
assert a.rd(GRIP, MODE, 1) == 5 and a.rd(GRIP, HWERR, 1) == 0
start = s32(a.rd(GRIP, PRES, 4)); print("start", start)
a.wr(GRIP, GOAL_I, 2, int(450 / MA)); a.wr(GRIP, P_ACC, 4, 5); a.wr(GRIP, P_VEL, 4, 15)
a.wr(GRIP, GOAL, 4, start); a.wr(GRIP, TORQUE, 1, 1)
try:
    for goal in (start - 300, start + 300, start):
        a.wr(GRIP, GOAL, 4, goal); last = None; still = 0; peak = 0; trail = []; t = time.time()
        while time.time() - t < 7 and still < 25:
            p = s32(a.rd(GRIP, PRES, 4)); trail.append(p); peak = max(peak, abs(s16(a.rd(GRIP, PRES_I, 2))) * MA)
            still = still + 1 if last is not None and abs(p - last) < 3 and time.time() - t > 2 else 0; last = p; time.sleep(.05)
        print("   path", trail[::6]); print(f"asked {goal}, reached {last}, strongest push {peak:.0f} mA"); time.sleep(.5)
finally:
    a.wr(GRIP, TORQUE, 1, 0); print("gripper loose again")
