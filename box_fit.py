"""Fit the rim to the saved pictures, starting from a rough rectangle; also the die's place and height. box_fit.py DIR"""
import sys, json, cv2, math, numpy as np, cammodel
from box import *
D = sys.argv[1]; par = np.array(json.load(open("calibration.json"))["par"]); tz = -.133
VV = json.load(open("box_views.json")); V = [(q, edge_picture(cv2.imread(f"{D}/{f}"))) for q, f, _ in VV]
q2 = VV[1][0]; C = np.array([cammodel.locate(par, q2, np.array(p, float), tz + .092) for p in ((533, 338), (738, 330), (768, 520), (518, 518))]) * 1000
print("corners seen by eye", C.round().tolist(), "sides", [round(float(np.linalg.norm(C[i] - C[(i + 1) % 4]))) for i in range(4)])
m = C.mean(0) / 1000; d = (C[0] - C[1] + C[3] - C[2]); th = math.atan2(d[1], d[0])                       # long side runs across
p = np.array([*m, th, np.mean([np.linalg.norm(C[0] - C[1]), np.linalg.norm(C[3] - C[2])]) / 1000, np.mean([np.linalg.norm(C[1] - C[2]), np.linalg.norm(C[0] - C[3])]) / 1000])
s, _ = score(V, par, Box(*p), tz); rng = np.random.default_rng(0); S = np.array([.006, .006, .03, .008, .008])
for k in range(1500):
    t = p + rng.normal(size=5) * S * (1 - .85 * k / 1500); u, _ = score(V, par, Box(*t), tz)
    if u > s: p, s = t, u
b = Box(*p); print(f"rim: centre {p[0]*1000:.0f},{p[1]*1000:.0f} long side {p[3]*1000:.0f} at {math.degrees(p[2]):.0f} deg, short side {p[4]*1000:.0f}, score {s:.0f}")
P = [(q, np.array(c)) for q, _, c in VV if c]; x = np.array([.17, -.08, tz + .015])                   # die: least squares over x, y, z
for _ in range(20):
    r = np.concatenate([cammodel.project(par, q, x) - uv for q, uv in P]); J = np.column_stack([np.concatenate([(cammodel.project(par, q, x + e) - cammodel.project(par, q, x - e)) / 2e-4 for q, _ in P]) for e in np.eye(3) * 1e-4]); x = x - np.linalg.lstsq(J, r, rcond=None)[0]
print("die centre", (x[:2] * 1000).round().tolist(), f"height {1000*(x[2]-tz):.0f} mm above the table, pixel error {np.abs(r).max():.1f}, height uncertainty +-{1000*2*math.sqrt(np.linalg.inv(J.T@J)[2,2]):.0f} mm")
for tip in (.009, .012, .018): print(f"tips {tip*1000:.0f} mm above table: room {b.hand_room(x[0], x[1], tip)*1000:.0f} mm")
json.dump(dict(box=[float(v) for v in p], die=x.tolist()), open("box.json", "w"))
for (q, f, _), n in zip(VV, range(9)):
    o = cv2.imread(f"{D}/{f}"); K = b.corners()
    for A, B in zip(K, np.roll(K, -1, 0)): cv2.polylines(o, [np.array([cammodel.project(par, q, (*(A + k * (B - A)), tz + b.H)) for k in np.linspace(0, 1, 30)]).astype(int)], False, (0, 170, 0), 1)
    cv2.imwrite(f"{D}/fit{n}.jpg", o[290:540, 470:900])
