"""Press Enter, the arm finds the red die and picks it up.  run.py sim | run.py real PORT"""
import sys, json, os
from work import Worker, CAL
if sys.argv[1] == "sim":
    from simarm import SimArm; arm = SimArm(noise=4)
else:
    sys.exit("The real arm is switched on here after the first supervised movements.")
w = Worker(arm)
if arm.real and os.path.exists(CAL): w.H = __import__("numpy").array(json.load(open(CAL))["H"])
else: w.to_look(); w.grab(.17, 0); w.calibrate(w.grid()); arm.grip(1)
while True:
    try: s = input("\nEnter = pick up the die, q = quit: ")
    except EOFError: break
    if s.strip() == "q": break
    if w.pick():
        input("Holding the die. Enter = put it down: "); w.put(.17, 0); w.to_look()
