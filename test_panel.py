"""Checks the control page end to end with the pretend arm."""
import json, math, threading, time, urllib.request, urllib.error
from http.server import ThreadingHTTPServer
import demo_arm, panel      # demo_arm first: it points the code at its own box file
import realarm; demo_arm.SPEED = 5; realarm.MAX_STEP *= 3      # hurry: nothing real moves here
c = panel.Controller(demo_arm.make); s = ThreadingHTTPServer(("127.0.0.1", 0), panel.handler(c)); threading.Thread(target=s.serve_forever, daemon=True).start(); U = f"http://127.0.0.1:{s.server_port}"; A = demo_arm.ARM
def get(p): return urllib.request.urlopen(U + p, timeout=5).read()
def post(p, h={"X-Arm": "1"}):
    try: r = urllib.request.urlopen(urllib.request.Request(U + p, b"", h), timeout=5); return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e: b = e.read(); return e.code, json.loads(b) if b[:1] == b"{" else {}
def wait(t=60):
    t0 = time.time()
    while c.state == "busy" and time.time() - t0 < t: time.sleep(.05)
    return c.state
def ok(name, x): print("ok  " if x else "FAIL", name, "" if x else (c.state, list(c.log)[-4:])); R.append(bool(x))
R = []; r0 = list(A.t); get("/state"); get("/camera.jpg"); time.sleep(.5)
ok("opening the page moves nothing and leaves the motors loose", A.t == r0 and not A.on)
ok("a press from another web page is refused", post("/do/pick", {})[0] == 403 and A.t == r0)
ok("throwing with nothing in the hand is refused", post("/do/throw")[0] == 409)
ok("pick starts", post("/do/pick")[0] == 200); ok("a second press meanwhile is refused", post("/do/round")[0] == 409); ok("picked", wait() == "holding" and A.held)
import numpy as np; ok("the outline is drawn on the picture", np.abs(c.outline(c.picture()).astype(int) - c.frame).sum() > 1e5); post("/do/throw"); ok("thrown", wait() == "ready" and not A.held and c.count["thrown"] == 1)
demo_arm.DIE[:] = [.186, -.098]; post("/do/pick"); q = list(A.t)
while c.state == "busy" and max(abs(x - y) for x, y in zip(A.t, q)) < 60: time.sleep(.002)          # it is really moving now
post("/do/stop"); time.sleep(.1); p = list(A.t); s = wait(5); time.sleep(.6); ok("stop works in mid-movement: still within 0.1 s", s == "stopped" and A.t == p and max(abs(x - y) for x, y in zip(p, q)) >= 60); ok("and the arm keeps holding", A.on)
post("/do/pick"); ok("works again after a stop", wait() == "holding"); post("/do/fold"); ok("folds and lets go", wait() == "resting" and not A.on)
demo_arm.DIE[:] = [.186, -.098]; post("/do/pick")
import kin
while c.state == "busy" and kin.fk(A.joints())[2] + .133 > .05: time.sleep(.005)
low = kin.fk(A.joints())[2] + .133; post("/do/stop"); wait(3); ok(f"stopped with the hand down in the box ({low*1000:.0f} mm)", c.state == "stopped" and low < .06)
path = []; run = threading.Event(); 
def spy():
    while not run.is_set(): path.append(kin.fk(A.joints())[:3]); time.sleep(.004)
threading.Thread(target=spy, daemon=True).start(); post("/do/fold"); ok("folds from inside the box", wait() == "resting"); run.set()
x0, y0 = path[0][:2]; side = [math.hypot(x - x0, y - y0) for x, y, z in path if z + .133 < .10]; ok(f"going straight up first (sideways {max(side)*1000:.1f} mm while below the rim)", max(side) < .004)
demo_arm.DIE[:] = [.186, -.098]; post("/do/round"); ok("a full round ends folded and loose", wait(90) == "resting" and not A.on and c.count["thrown"] == 2)
demo_arm.DIE[0] = None; post("/do/pick"); ok("no die: says so and stays ready", wait() == "ready" and "can't see" in c.note); post("/do/fold"); wait()
ok("switch to the table", post("/place/table")[0] == 200); demo_arm.DIE[:] = [.17, 0]; post("/do/pick"); ok("picks on the table", wait() == "holding"); post("/do/throw"); ok("table throw", wait() == "ready")
ok("no shutdown while the arm is up", post("/do/off")[0] == 409); post("/do/fold"); wait(); ok("shutdown offered at rest", post("/do/off")[0] == 200 and "shutting down" in c.note)
print(f"{sum(R)} of {len(R)} passed"); raise SystemExit(0 if all(R) else 1)
