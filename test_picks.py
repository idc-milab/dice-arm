"""Learn the camera once, then pick the die from random places. Args: seed picks [fixed]"""
import sys, math, random, time, numpy as np
from simarm import SimArm; from work import Worker
seed, n, fixed = int(sys.argv[1]), int(sys.argv[2]), len(sys.argv) > 3; random.seed(seed); t = time.time()
a = SimArm(fixed=fixed, die=(.17, 0, 0), noise=5, seed=seed, cam_err=(random.uniform(-.01, .01), random.uniform(-.008, .008), random.uniform(-.12, .12)))
w = Worker(a, fixed=fixed, say=lambda s: None); w.to_look(); assert w.grab(.17, 0)
c = w.calibrate(w.grid()); assert c, "calibration failed"
ok = 0; errs = []
for i in range(n):
    r, th = random.uniform(.12, .225), random.uniform(-.35, .35); a.arm = None
    a.grip(1); w.to_look(); a.put_die(r * math.cos(th), r * math.sin(th), th + random.uniform(-.12, .12))
    p = a.die_pos(); d = w.see()
    if not d: print("not seen", round(r, 3), round(th, 2)); continue
    errs.append(math.dist(w.locate(d), p[:2]) * 1000)
    got = w.pick(); lifted = a.die_pos()[2] > w.tz + .05; ok += got and lifted
    if not (got and lifted): print("miss", round(r, 3), round(th, 2), "says", got, "err mm", round(errs[-1], 1))
print(f"seed {seed}: cal worst {c['worst_mm']:.1f} mm, picked {ok}/{n}, location error mean {np.mean(errs):.1f} max {max(errs):.1f} mm, {time.time()-t:.0f}s, arm-table touches {a.touches}, lowest fingertip {a.low*1000:.1f} mm above table")
