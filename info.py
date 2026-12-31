"""Read-only look at the board and motors. Usage: info.py PORT"""
import sys, math, kin
from realarm import RealArm, IDS
a = RealArm(sys.argv[1]); f = a.scan(); print("motors found (id: model):", f)
if set(IDS) <= set(f):
    for i, s in a.status().items(): print(i, s)
    q = a.joints(); print("joints deg", [round(math.degrees(v)) for v in q]); x, y, z, p = kin.fk(q)
    print(f"fingertips {x*100:.1f} cm forward, {y*100:.1f} left, {z*100:.1f} above base, pointing {math.degrees(p):.0f} deg down")
