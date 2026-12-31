from real import *
w = connect(); w.put(.17, 0); w.to_look(); d = w.see(); print("die at", [round(1000*v) for v in w.locate(d)] if d else None, flush=True); rest(w); time.sleep(1); print("resting at", [round(math.degrees(v)) for v in w.arm.joints()])
