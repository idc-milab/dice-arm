"""Press Enter: the arm finds the red die wherever it lies in reach, and picks it up.   run.py (real arm) | run.py sim"""
import sys, time, math
if len(sys.argv) > 1 and sys.argv[1] == "sim":
    from simarm import SimArm; from work import Worker
    arm = SimArm(noise=4); w = Worker(arm); w.say = print; w.to_look(); w.grab(.17, 0); w.calibrate(w.grid()); w.put(.17, 0); rest = None
    class ArmStopped(Exception): pass
else:
    from real import connect, rest, ArmStopped; import toss
    print("Connecting to the arm. It will rise slowly, keep clear..."); w = connect()
w.arm.grip(1); w.to_look(); holding = False; n = good = 0
while True:
    print("\n" + ("Holding the die." if holding else f"Ready. Throw or place the die in front of the arm, 11 to 23 cm from its base.   ({good} of {n} picked)"))
    try: s = input(("ENTER = throw it (stand clear in front)" if holding else "Hands clear, then ENTER = pick it up") + "     q = rest and finish: ").strip().lower()
    except (EOFError, KeyboardInterrupt): s = "q"
    try:
        if s == "q":
            if holding: w.put(.17, 0)
            if rest: print("Folding back to rest..."); rest(w)
            break
        if holding:
            if rest:
                t = math.radians(-20); w.over(.14 * math.cos(t), .14 * math.sin(t), .12, exact=False); holding = False
                toss.play_real(w.arm, toss.plan(t), .04); time.sleep(.6)
            else: w.drop(); holding = False
            w.to_look(); continue
        t = time.time(); holding = w.pick(); n += 1; good += holding
        with open("picks.log", "a") as f: f.write(f"{time.strftime('%F %T')} {'picked' if holding else 'missed'} aim {w.last_aim} {time.time()-t:.0f}s\n")
        if not holding: w.arm.grip(1); w.to_look()
    except KeyboardInterrupt: print("\nStopped. The arm is holding where it is."); w.arm.stop() if hasattr(w.arm, "stop") else None
    except (ArmStopped, ValueError, IOError) as e: print("Stopped:", e)
