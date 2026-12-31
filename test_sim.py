import sys, math, time, numpy as np, cv2
from simarm import SimArm; from work import Worker
out = sys.argv[1]
a = SimArm(die=(.17, 0, 0), noise=4); w = Worker(a); t = time.time()
w.to_look(); im = a.picture(); cv2.imwrite(out + "/look.png", im); cv2.imwrite(out + "/view.png", a.view()); print("sees", w.see(1), round(time.time()-t,1))
print("first grab", w.grab(.17, 0), a.die_pos().round(3)); cv2.imwrite(out + "/held.png", a.view())
