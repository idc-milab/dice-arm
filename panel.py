"""The arm's control page. Runs on the Pi and starts with it; open http://dice-arm.local in a browser on the same Wi-Fi.

Nothing moves when it starts: the motors are first switched on by a press. One action at a time; Stop works in the middle of one.
panel.py [--port 80] [--demo]      --demo pretends to have an arm, for trying the page on any computer."""
import argparse, collections, json, math, os, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2
HERE = os.path.dirname(os.path.abspath(__file__))
REST = [math.radians(v) for v in (0, -102, 80, 46)]
# which actions make sense in which state
ALLOWED = {"resting": ("pick", "round", "off"), "ready": ("pick", "round", "fold"), "holding": ("throw", "open", "fold"), "stopped": ("pick", "fold", "open"), "busy": ("stop",)}


class Controller:
    """Owns the arm. A single worker thread does the moving; the page only asks."""

    def __init__(self, make=None):
        self.make = make or self.real; self.w = None; self.state = "resting"; self.doing = None; self.place = "box"; self.note = ""
        self.log = collections.deque(maxlen=40); self.count = dict(picked=0, tried=0, thrown=0); self.lock = threading.Lock(); self.frame = None; self.frame_t = 0
        self.cam = None; self.cam_lock = threading.Lock(); self.cam_error = None; self.q = None

    # --- camera: one owner, shared by the page and the arm
    def picture(self):
        with self.cam_lock:
            if self.cam is None:
                try: self.cam = self.make("camera"); self.cam_error = None
                except Exception as e: self.cam_error = str(e); raise IOError("camera: " + str(e))
            im = self.cam.picture()
        self.frame, self.frame_t = im, time.time(); return im

    def jpeg(self):
        if self.state != "busy" and time.time() - self.frame_t > .4: self.picture()      # while the arm works, show the pictures it takes itself
        im = self.outline(self.frame) if self.state != "busy" else self.frame
        return cv2.imencode(".jpg", cv2.resize(im, None, fx=.6, fy=.6), [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()

    def outline(self, im):
        """Draw where the arm believes the rim of the box is, so a person can slide the box onto it."""
        w = self.w
        if self.place != "box" or w is None or w.box is None or self.q is None: return im
        import numpy as np, cammodel
        im = im.copy(); K = w.box.corners(); L = [cammodel.project_many(w.par, self.q, [(*(A + k * (B - A)), w.tz + w.box.H) for k in np.linspace(0, 1, 25)]) for A, B in zip(K, np.roll(K, -1, 0))]
        cv2.polylines(im, [np.concatenate(L).astype(int)], True, (70, 200, 60), 3); return im

    def look_first(self):
        """After a restart the arm may still be up and holding: say so instead of calling it resting."""
        if self.make != self.real: return
        try:
            import glob
            from realarm import RealArm, TORQUE
            a = RealArm(glob.glob("/dev/ttyACM*")[0])
            if a.rd(12, TORQUE, 1): self.state = "stopped"; self.say("The arm is up and holding.")
            a.port.closePort()
        except Exception as e: self.say(f"Motors not checked: {e}")

    # --- the arm
    @staticmethod
    def real(what):
        if what == "camera":
            from real import camera; return camera()
        import glob
        from realarm import RealArm, IDS, GRIP, TORQUE, GOAL_I, MA
        from work import Worker, CAL
        ports = glob.glob("/dev/ttyACM*") + glob.glob("/dev/cu.usbmodem*")
        if not ports: raise IOError("The USB cable of the motor board is not connected to the Pi.")
        a = RealArm(ports[0])
        if len(a.scan()) < 5: raise IOError("The motors have no power. Check the battery and the switch on the motor board.")
        if a.rd(12, TORQUE, 1) == 0:
            if any(abs(p - r) > math.radians(20) for p, r in list(zip(a.joints(), REST))[1:]):
                raise IOError("The arm is not in its resting pose. Fold it back by hand, gently, and try again.")
            a.hold()
        else: a.goal = a.joints()
        for i in IDS: a.wr(i, GOAL_I, 2, int(a.limit / MA))
        a.wr(GRIP, GOAL_I, 2, int(650 / MA)); w = Worker(a, cal=json.load(open(CAL))); w.pace = 1.8; return w

    def say(self, s): self.note = s; self.log.append(time.strftime("%H:%M:%S ") + s)

    def ask(self, cmd):
        """Start an action, or say why not."""
        if cmd == "stop":
            if self.w: self.w.arm.cancel = True
            self.say("Stop pressed."); return None
        with self.lock:
            if cmd not in ALLOWED[self.state]: return f"not possible now ({self.state})"
            if cmd == "off": self.say("The Pi is shutting down. Wait 15 seconds, then disconnect the battery."); self.power_off(); return None
            before, self.state, self.doing = self.state, "busy", cmd
        threading.Thread(target=self.run, args=(cmd, before), daemon=True).start(); return None

    def power_off(self):
        """Only from the resting pose. Needs no sign-in, so anyone in the lab can switch the Pi off properly."""
        if self.make == self.real: threading.Timer(1.5, lambda: os.system("sudo systemctl poweroff")).start()

    def set_place(self, place):
        if place not in ("box", "table"): return "unknown place"
        if self.state == "busy": return "not while the arm is moving"
        self.place = place; self.say("Working " + ("in the box." if place == "box" else "on the open table.")); return None

    def prepare(self):
        if self.w is None:
            self.w = w = self.make("arm"); w.say = self.say; w.arm.picture = self.picture; self.table_look = list(w.look)
        w = self.w; w.arm.cancel = False
        if self.place == "box":
            from box import Box; from work import BOX
            if w.box is None: w.use_box(Box(*json.load(open(BOX))["box"]), .016)
        elif w.box is not None: self.lift(); w.box = None; w.arm.extra = None; w.die_z = w.tz + .0125; w.look = list(self.table_look)
        return w

    def lift(self):
        """Go straight up if the hand is low, for example after a stop inside the box."""
        import kin
        w = self.w; x, y, z, p = kin.fk(w.arm.joints()); top = (w.box.H + .024) if w.box else .09
        if z - w.tz < top:
            extra, w.arm.extra = w.arm.extra, None                         # it may already be touching a wall; up is the way out
            try: w.down(x, y, top, pitch=min(p, math.pi / 2) if p < math.pi / 2 - .02 else None)
            finally: w.arm.extra = extra

    def run(self, cmd, before):
        end = before
        try:
            w = self.prepare(); a = w.arm; end = "stopped"
            if before == "stopped": self.lift()
            if cmd in ("pick", "round"):
                self.count["tried"] += 1; a.grip(1); ok = w.pick_box() if w.box else w.pick(); self.count["picked"] += bool(ok)
                if not ok: w.to_look()
                end = "holding" if ok else "ready"
            if cmd == "throw" or (cmd == "round" and end == "holding"):
                end = "stopped"; (w.throw_box if w.box else self.table_throw)(); self.count["thrown"] += 1; w.to_look(); self.say("Thrown."); end = "ready"
            if cmd == "open": end = "stopped"; a.grip(1); end = "ready"
            if cmd in ("fold", "round"):
                end = "stopped"; from real import rest
                if cmd == "fold":
                    self.lift()
                    if before == "holding": a.grip(1)                       # let the die fall back first
                a.extra = None; rest(w); self.w = None; end = "resting"     # connected afresh at the next press
                if hasattr(a.port, "closePort"): a.port.closePort()
                if cmd == "fold": self.say("Folded and loose.")
        except BaseException as e:                                           # also SystemExit from deeper code
            self.say(f"Stopped: {e}")
            if self.w is None: end = before
        try: self.q = self.w.arm.joints() if self.w else None               # read here: only this thread talks to the motors
        except Exception: self.q = None
        self.state, self.doing = end, None

    def table_throw(self):
        import kin, toss
        w = self.w; t = math.radians(-20); w.over(.14 * math.cos(t), .14 * math.sin(t), .12, exact=False); toss.play_real(w.arm, toss.plan(t), .04); time.sleep(.6)

    def view(self): return dict(state=self.state, doing=self.doing, place=self.place, note=self.note, log=list(self.log)[-12:], count=self.count, can=ALLOWED[self.state], camera=self.cam_error)


def handler(c):
    page = open(f"{HERE}/panel.html", "rb").read()

    class H(BaseHTTPRequestHandler):
        def send(self, code, kind, body):
            self.send_response(code); self.send_header("Content-Type", kind); self.send_header("Content-Length", str(len(body))); self.send_header("Cache-Control", "no-store"); self.end_headers(); self.wfile.write(body)

        def do_GET(self):
            p = self.path.split("?")[0]
            try:
                if p == "/": self.send(200, "text/html; charset=utf-8", page)
                elif p == "/state": self.send(200, "application/json", json.dumps(c.view()).encode())
                elif p == "/camera.jpg": self.send(200, "image/jpeg", c.jpeg())
                else: self.send(404, "text/plain", b"not here")
            except (BrokenPipeError, ConnectionResetError): pass
            except Exception as e: self.send(503, "text/plain", str(e).encode())

        def do_POST(self):
            # the special header keeps other web pages in the same browser from pressing buttons here
            if self.headers.get("X-Arm") != "1": return self.send(403, "text/plain", b"no")
            what, _, arg = self.path.strip("/").partition("/")
            err = c.ask(arg) if what == "do" and arg in ("pick", "throw", "round", "open", "fold", "stop", "off") else c.set_place(arg) if what == "place" else "unknown"
            self.send(409 if err else 200, "application/json", json.dumps(dict(error=err, **c.view())).encode())

        def log_message(self, *a): pass
    return H


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--port", type=int, default=8000); ap.add_argument("--demo", action="store_true"); o = ap.parse_args()
    if o.demo:
        from demo_arm import make; c = Controller(make)
    else: c = Controller(); c.look_first()
    print(f"control page on port {o.port}", flush=True); ThreadingHTTPServer(("0.0.0.0", o.port), handler(c)).serve_forever()
