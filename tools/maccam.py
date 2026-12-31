"""A camera of the Mac, by name: the iPhone standing next to the arm. maccam.py NAME OUT.jpg takes one picture."""
import subprocess, time, json, cv2


def names():
    o = json.loads(subprocess.run(["system_profiler", "-json", "SPCameraDataType"], capture_output=True, text=True).stdout)
    return [c["_name"] for c in o["SPCameraDataType"]]


class MacCamera:
    def __init__(self, name="OMER Camera"):
        n = names(); assert name in n, f"{name} is not connected; the Mac sees {n}"
        # OpenCV numbers cameras by their unique id, not by name, so check the picture before trusting the number
        self.c = cv2.VideoCapture(sorted(range(len(n)), key=lambda i: n[i] != name)[0], cv2.CAP_AVFOUNDATION)
        assert self.c.isOpened(), "the Mac did not open the camera (permission?)"
        t = time.time()
        while time.time() - t < 3: self.c.read()

    def picture(self):
        for _ in range(8): self.c.grab()          # skip frames from before the arm stopped
        ok, im = self.c.read(); assert ok, "no picture"; return im


if __name__ == "__main__":
    import sys
    from detect import find_red, draw
    im = MacCamera(sys.argv[1]).picture(); d = find_red(im); cv2.imwrite(sys.argv[2], draw(im, d)); print(im.shape, d and d["center"])
