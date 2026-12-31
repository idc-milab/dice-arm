"""Turn joint 1 a few degrees each way and report where it settles and whether it shakes. turn_test.py PORT P:I:D ..."""
import sys, time, statistics as st
from realarm import *
a = RealArm(sys.argv[1]); i = 11
assert all(a.rd(k, TORQUE, 1) == 0 for k in IDS)
start = s32(a.rd(i, PRES, 4))
try:
    for G, I, D in (map(int, x.split(":")) for x in sys.argv[2:]):
        for r, v in ((84, G), (82, I), (80, D)): a.wr(i, r, 2, v)
        a.wr(i, GOAL_I, 2, int(500 / MA)); g = s32(a.rd(i, PRES, 4)); a.wr(i, GOAL, 4, g); a.wr(i, TORQUE, 1, 1); out = []
        for tgt in (start + 60, start + 63, start - 60, start):
            n = max(5, abs(tgt - g) // 3); g0 = g
            for k in range(1, n + 1): a.wr(i, GOAL, 4, round(g0 + (tgt - g0) * k / n)); time.sleep(.012)
            g = tgt; time.sleep(.4); p, c, t = [], [], time.time()
            while time.time() - t < .6: p.append(s32(a.rd(i, PRES, 4))); c.append(s16(a.rd(i, PRES_I, 2)) * MA)
            out.append(f"{st.mean(p)-tgt:+.0f}(range {max(p)-min(p)}, {st.pstdev(c):.0f}mA)")
        a.wr(i, TORQUE, 1, 0); print(f"P={G} I={I} D={D}: off target", " ".join(out))
finally: a.wr(i, TORQUE, 1, 0)
