"""Pick the red die, measure how fast the fingers let go, pick it again. throw1.py"""
from real import *
import statistics as st
w = connect(); a = w.arm; a.grip(1)
if not w.pick(): raise SystemExit("no pick")
x, y, z, p = kin.fk(a.joints()); w.over(.17, 0, .06); w.down(.17, 0, .010)
r = []; t0 = time.monotonic(); a.wr(GRIP, GOAL, 4, a.grip_open)
while time.monotonic() - t0 < .5: r.append((time.monotonic() - t0, s32(a.rd(GRIP, PRES, 4))))
g0 = r[0][1]; print("grip from", g0, "to", r[-1][1])
for d in (5, 15, 40, 100, 200): print(f"  moved {d} ticks after {next((t for t, g in r if g - g0 >= d), None)}")
w.over(.17, 0, .09); w.to_look(); print("picked again" if w.pick() else "missed")
