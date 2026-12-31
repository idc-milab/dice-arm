"""Find how far the fingers close and open (arm holding still), with a picture at each end. grip_range.py PORT OUTDIR"""
import sys, cv2
from realarm import *; from picam import PiCamera
a = RealArm(sys.argv[1]); cam = PiCamera(); assert a.rd(12, TORQUE, 1) == 1
a.wr(GRIP, GOAL_I, 2, int(450 / MA)); p = s32(a.rd(GRIP, PRES, 4)); a.wr(GRIP, GOAL, 4, p); a.wr(GRIP, TORQUE, 1, 1)
for name, step in (("low", -12), ("high", 12)):
    g = s32(a.rd(GRIP, PRES, 4)); hist = []
    while len(hist) < 260:
        g += step; a.wr(GRIP, GOAL, 4, g); time.sleep(.02); p = s32(a.rd(GRIP, PRES, 4)); hist.append(p)
        if abs(g - p) > 220: break
    a.wr(GRIP, GOAL, 4, p); time.sleep(.3); p = s32(a.rd(GRIP, PRES, 4)); print(name, "end", p, "after", len(hist), "steps"); cv2.imwrite(f"{sys.argv[2]}/grip_{name}.jpg", cam.picture())
