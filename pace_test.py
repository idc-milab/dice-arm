"""No die needed: time the pictures and a dry cycle in the air at a given pace, and watch for shaking."""
from real import *
w = connect(); a = w.arm; t = time.time(); [a.picture() for _ in range(5)]; print(f"picture {(time.time()-t)/5:.2f}s, pace {w.pace}", flush=True)
def still():
    j = [];  t = time.time()
    while time.time() - t < .5: j.append([p for _, p in a._state()])
    return [round(math.degrees(max(r[k] for r in j) - min(r[k] for r in j)), 2) for k in range(4)]
w.to_look(); w.over(.17, 0, .08)
for name, f in (("look", w.to_look), ("over right", lambda: w.over(.17, -.07, .08)), ("line down to 3 cm", lambda: w.down(.17, -.07, .030)), ("up", lambda: w.over(.17, -.07, .09, exact=False)), ("swing left", lambda: w.over(.16, .06, .10)), ("close", lambda: a.grip(0)), ("open", lambda: a.grip(1)), ("look", w.to_look)):
    t = time.time(); f(); d = time.time() - t; e = [round(math.degrees(p - g), 2) for p, g in zip(a.joints(), a.goal)]; print(f"{name}: {d:.2f}s, off by {e} deg, shake {still()}", flush=True)
