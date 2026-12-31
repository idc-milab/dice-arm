"""The arm's camera seen from the Mac, through the Pi."""
import os, subprocess, numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__))


class PiCamera:
    def __init__(self):
        self.p = subprocess.Popen([f"{HERE}/pi.sh", "cd dice-arm && python3 camserve.py 2>/tmp/cam.err"], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        while True:
            l = self.p.stdout.readline()
            if not l: raise IOError("the camera did not start; see /tmp/cam.err on the Pi")
            if l == b"READY\n": break

    def picture(self):
        self.p.stdin.write(b"\n"); self.p.stdin.flush(); n = self.p.stdout.read(8)
        if len(n) < 8: raise IOError("the camera stopped")
        return cv2.imdecode(np.frombuffer(self.p.stdout.read(int(n)), np.uint8), 1)
