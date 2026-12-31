"""Only reads: write down the joint angles while someone moves the loose arm by hand. watch_hand.py PORT SECONDS"""
import sys,time,json,math
from realarm import RealArm,IDS,GRIP,PRES,TORQUE,s32
a=RealArm(sys.argv[1]); assert all(a.rd(i,TORQUE,1)==0 for i in IDS+[GRIP]),"motors are holding"
end=time.time()+float(sys.argv[2]); last=None; f=open("hand.log","w")
while time.time()<end:
    try: t=[s32(a.rd(i,PRES,4)) for i in IDS+[GRIP]]
    except IOError: time.sleep(.5); continue
    if last is None or max(abs(x-y) for x,y in zip(t,last))>=6: f.write(time.strftime("%H:%M:%S ")+json.dumps([round((v-2048)*360/4096) for v in t])+"\n"); f.flush(); last=t
    time.sleep(.1)
