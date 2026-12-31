"""Pick the die from the box saved in box.json, with pictures. PACE sets the speed."""
import json, cv2
from real import *; from box import Box
B = json.load(open("box.json")); w = connect(); a = w.arm; out = sys.argv[1]
w.use_box(Box(*B["box"]), .016)
try: ok = w.pick_box(); 
except (ArmStopped, ValueError) as e: print("STOPPED:", e, [round(math.degrees(v)) for v in a.joints()], "tip mm above table", round(1000 * (kin.fk(a.joints())[2] - w.tz))); ok = False
cv2.imwrite(f"{out}/boxpick.jpg", a.picture()); print("RESULT", ok, "grip", s32(a.rd(GRIP, PRES, 4)), "aim", [round(1000 * v, 1) for v in w.last_aim[:2]], "tip", round(1000 * (kin.fk(a.joints())[2] - w.tz)), "currents", [round(c) for c in a.currents()])
