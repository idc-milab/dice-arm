"""Runs on the Pi: for every line on stdin, take a fresh picture and send it as <8-digit size><jpeg>."""
import sys, cv2
from camera import Camera
c = Camera(); o = sys.stdout.buffer; o.write(b"READY\n"); o.flush()
for _ in sys.stdin:
    j = cv2.imencode(".jpg", c.picture(), [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes(); o.write(b"%08d" % len(j) + j); o.flush()
