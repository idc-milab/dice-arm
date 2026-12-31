"""Everything together for the real arm: motors from the Mac, camera from the Pi."""
import glob, json, math, os, sys
from realarm import *
from work import Worker, CAL


def camera():
    """The arm's camera: directly when this runs on the Pi, through the Pi when it runs on the Mac."""
    if sys.platform == "linux":
        from camera import Camera; return Camera()
    from picam import PiCamera; return PiCamera()


def connect(say=print):
    ports = glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*")
    if not ports: raise SystemExit("The arm's USB cable is not connected.")
    a = RealArm(ports[0]); cam = camera(); a.picture = cam.picture
    if a.rd(12, TORQUE, 1) == 0: a.hold()
    else: a.goal = a.joints()
    for i in IDS: a.wr(i, GOAL_I, 2, int(a.limit / MA))
    a.wr(GRIP, GOAL_I, 2, int(650 / MA)); w = Worker(a, cal=json.load(open(CAL)), say=lambda s: say(s, flush=True)); w.pace = float(os.environ.get("PACE", 2.2)); return w


def rest(w):
    """Fold back to where the arm lies by itself, then let go."""
    w.pace = 1.0
    a = w.arm; q = [a.joints()[0], math.radians(-60), math.radians(70), math.radians(55)]; w.go(q, .5)
    w.go([0, math.radians(-60), math.radians(70), math.radians(55)], .5); w.go([0, math.radians(-102), math.radians(79), math.radians(46)], .4)
    for i in IDS + [GRIP]: a.wr(i, TORQUE, 1, 0)
