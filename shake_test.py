"""Hold joint 1 only, where it is, and measure how much it shakes with different damping. shake_test.py PORT P:D [P:D ...]"""
import sys, time, statistics as st
from realarm import *
a = RealArm(sys.argv[1]); i = 11
assert all(a.rd(k, TORQUE, 1) == 0 for k in IDS)
try:
    for G, D in (map(int, x.split(":")) for x in sys.argv[2:]):
        a.wr(i, 84, 2, G); a.wr(i, 80, 2, D); now = s32(a.rd(i, PRES, 4)); a.wr(i, GOAL_I, 2, int(500 / MA)); a.wr(i, GOAL, 4, now); a.wr(i, TORQUE, 1, 1)
        a.wr(i, GOAL, 4, now + 12)                      # one degree nudge, to start any shaking
        p, c, t = [], [], time.time()
        while time.time() - t < 1.5: p.append(s32(a.rd(i, PRES, 4))); c.append(s16(a.rd(i, PRES_I, 2)) * MA)
        a.wr(i, TORQUE, 1, 0); n = len(p) // 3
        m = st.mean(c[n:]); z = sum((x - m) * (y - m) < 0 for x, y in zip(c[n:], c[n + 1:])); print(f"P={G} D={D}: ~{z/2:.0f} Hz: position range {max(p[n:])-min(p[n:])} ticks, current {min(c[n:]):.0f}..{max(c[n:]):.0f} mA, spread {st.pstdev(c[n:]):.0f}, off target {st.mean(p[n:])-now-12:+.0f}")
        time.sleep(.5)
finally: a.wr(i, TORQUE, 1, 0)
