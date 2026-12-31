"""One round from the resting pose: rise, find the die in the box, pick it up, throw it back in, fold to rest. final_run.py [OUTDIR]"""
import cv2
from real import *; from box import Box


def main():
    w = connect(); a = w.arm; out = sys.argv[1] if len(sys.argv) > 1 else None; w.use_box(Box(*json.load(open("box.json"))["box"]), .016)
    try:
        a.grip(1); ok = w.pick_box()
        if out: cv2.imwrite(f"{out}/picked.jpg", a.picture())
        if ok:
            time.sleep(.6); w.throw_box(); w.to_look(); d = w.see_still(); p = w.locate(d) if d else None
            print("THROWN,", "in the box" if p and w.box.room([p]) > 0 else "not seen in the box", p and [round(1000 * v) for v in p], flush=True)
            if out: cv2.imwrite(f"{out}/final.jpg", a.picture())
        else: print("NO PICK", flush=True)
        a.extra = None; rest(w); print("resting")
    except (ArmStopped, ValueError) as e: print("STOPPED:", e)


if __name__ == "__main__": main()
