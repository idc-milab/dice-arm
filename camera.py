"""The camera on the gripper (Pi ribbon camera). As a program: camera.py OUT.jpg takes one picture and marks the die."""
import time


class Camera:
    def __init__(self, size=(1296, 972)):
        from picamera2 import Picamera2
        self.c = Picamera2()
        from libcamera import Transform                     # the camera is mounted upside down
        self.c.configure(self.c.create_video_configuration(main={"size": size, "format": "RGB888"}, buffer_count=4, controls={"FrameRate": 30}, transform=Transform(hflip=1, vflip=1)))  # RGB888 = BGR in memory
        self.c.start(); time.sleep(1.5)

    def picture(self):
        """A picture taken after this call, so never one from before the arm stopped."""
        return self.c.capture_array("main", wait=True) if self.c.capture_metadata() else None


if __name__ == "__main__":
    import sys, cv2
    from detect import find_red, draw
    im = Camera().picture(); d = find_red(im); cv2.imwrite(sys.argv[1], draw(im, d))
    print({k: v for k, v in d.items() if k != "box"} if d else "no die found")
