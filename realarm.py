"""The real arm: five XM430-W350 motors (IDs 11-15) through an OpenCR (usb_to_dxl) or U2D2.

Safety: nothing here switches torque off by itself (the arm would fall), every joint has a current limit,
moves are streamed in small steps, and a move stops and holds if a joint falls behind or pushes too hard.
"""
import math, struct, time
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, GroupSyncWrite
import kin
IDS, GRIP = [11, 12, 13, 14], 15
MODE, ILIM, TORQUE, HWERR, GOAL_I, P_ACC, P_VEL, GOAL, PRES_I, PRES, VOLT, TEMP = 11, 38, 64, 70, 102, 108, 112, 116, 126, 132, 144, 146
TICK = 2 * math.pi / 4096
# How this arm's motors sit compared with ROBOTIS' model: angle = sign * (ticks - zero). From the side photo of 31.12
# 17:12 and the reading at that moment: joints 3 and 4 are assembled 135 and -45 degrees round (three and one steps
# of the 45-degree horn holes). Signs from moving the loose arm by hand; joint 3's sign follows from the 45-degree steps.
SIGN, ZERO, CONFIRMED = [1, 1, 1, 1], [2048, 2028, 490, 2534], True      # horn steps plus the small angles measured with the camera, 31.12 (fit_all.py)


def ticks(q, turns=(0, 0, 0, 0)): return [round(z + s * v / TICK) + 4096 * n for v, s, z, n in zip(q, SIGN, ZERO, turns)]
def angle(j, t):
    """Motors count whole turns only from switch-on, so take the turn that is physically possible."""
    v, (lo, hi) = SIGN[j] * (t - ZERO[j]) * TICK, kin.LIMITS[j]
    mid = (lo + hi) / 2
    return v - 2 * math.pi * round((v - mid) / (2 * math.pi))

MA = 2.69                                      # mA per current unit
MAX_STEP = math.radians(130) / 50              # 130 deg/s at 50 Hz


def s16(v): return v - 65536 if v > 32767 else v
def s32(v): return v - 2**32 if v > 2**31 - 1 else v


class ArmStopped(RuntimeError): pass


class RealArm:
    real = True

    def __init__(self, port, baud=1000000, table_z=-0.133):
        self.table_z = table_z
        self.port, self.pk = PortHandler(port), PacketHandler(2.0)
        if not self.port.openPort() or not self.port.setBaudRate(baud): raise IOError("can't open " + port)
        self.cancel = False; self.sag = [0.0] * 4; self.goal = None; self.extra = None; self.limit = 1000; self.grip_closed, self.grip_open = 1386, 1850      # end stops 1377 and 1989 (31.12); at the open stop the fingers jam, so stay off it
        try: self.turns = [round((s32(self.rd(i, PRES, 4)) - t) / 4096) for i, t in zip(IDS, ticks(self.joints()))]
        except IOError: self.turns = [0, 0, 0, 0]              # no motor power yet; hold() sets this again

    # --- low level ---
    def rd(self, i, a, n):
        for _ in range(3):
            v, c, e = {1: self.pk.read1ByteTxRx, 2: self.pk.read2ByteTxRx, 4: self.pk.read4ByteTxRx}[n](self.port, i, a)
            if c == 0: return v
        raise IOError(f"motor {i} does not answer")

    def wr(self, i, a, n, v):
        v &= (1 << 8 * n) - 1
        for _ in range(3):
            c, e = {1: self.pk.write1ByteTxRx, 2: self.pk.write2ByteTxRx, 4: self.pk.write4ByteTxRx}[n](self.port, i, a, v)
            if c == 0 and not e & 0x7F: return
        raise IOError(f"motor {i} refused register {a} (error {e})")

    def scan(self):
        found = {}
        for i in range(1, 31):
            model, c, _ = self.pk.ping(self.port, i)
            if c == 0: found[i] = model
        return found

    def status(self):
        out = {}
        for i in IDS + [GRIP]:
            out[i] = dict(torque=self.rd(i, TORQUE, 1), mode=self.rd(i, MODE, 1), error=self.rd(i, HWERR, 1), volt=self.rd(i, VOLT, 2) / 10,
                          temp=self.rd(i, TEMP, 1), ticks=s32(self.rd(i, PRES, 4)), mA=round(s16(self.rd(i, PRES_I, 2)) * MA), limit=self.rd(i, ILIM, 2))
        return out

    def joints(self): return [angle(j, s32(self.rd(i, PRES, 4))) for j, i in enumerate(IDS)]
    def currents(self): return [s16(self.rd(i, PRES_I, 2)) * MA for i in IDS]

    # --- power ---
    def hold(self, limit_mA=1000, grip_mA=650):
        """Take hold of the arm exactly where it is. Motors that already hold are left holding."""
        if not CONFIRMED: raise ArmStopped("joint directions are not confirmed yet")
        for i in IDS + [GRIP]:
            on, mode = self.rd(i, TORQUE, 1), self.rd(i, MODE, 1)
            if mode != 5:
                if on: raise ArmStopped(f"motor {i} is holding in mode {mode}; support the arm by hand before changing it")
                self.wr(i, MODE, 1, 5)
            # Changing the mode loads its own strong gains. The base joint has about 0.8 deg of play and nothing pressing on it,
            # so with those it shakes; measured 31.12: 100/0/1000 holds within 0.3 deg without shaking.
            for r, v in zip((84, 82, 80), (100, 0, 1000) if i == IDS[0] else (800, 0, 4700)): self.wr(i, r, 2, v)
            self.wr(i, P_ACC, 4, 0); self.wr(i, P_VEL, 4, 0)
            now = s32(self.rd(i, PRES, 4))
            self.wr(i, GOAL_I, 2, int((grip_mA if i == GRIP else limit_mA) / MA))
            if not on:
                self.wr(i, GOAL, 4, now); self.wr(i, TORQUE, 1, 1); self.wr(i, GOAL, 4, now)
        self.turns = [round((s32(self.rd(i, PRES, 4)) - t) / 4096) for i, t in zip(IDS, ticks(self.joints()))]
        self.limit = limit_mA; self.goal = self.joints()

    # --- moves ---
    def _send(self, q):
        g = GroupSyncWrite(self.port, self.pk, GOAL, 4)
        for i, t in zip(IDS, ticks(q, self.turns)): g.addParam(i, struct.pack("<i", t))
        g.txPacket()

    def _state(self):
        g = GroupSyncRead(self.port, self.pk, PRES_I, 10)
        for i in IDS: g.addParam(i)
        if g.txRxPacket() != 0: return None
        return [(s16(g.getData(i, PRES_I, 2)) * MA, angle(j, s32(g.getData(i, PRES, 4)))) for j, i in enumerate(IDS)]

    def move(self, q, seconds, exact=True, via=None):
        """Go to q. via = list of poses to pass through evenly (a straight line down); exact=False skips the fine settling."""
        lag = [math.radians(v) for v in (30, 15, 15, 15)]; push = 0.92
        for i, (v, (lo, hi)) in enumerate(zip(q, kin.LIMITS)):
            if not lo <= v <= hi: raise ValueError(f"joint {i+1} past its limit")
        a = list(self.goal); pts = [a] + [list(p) for p in (via or [])] + [list(q)]
        for A, B in zip(pts, pts[1:]):            # check the whole way, unless it starts out unsafe and gets out
            for k in range(1, 11):
                if not kin.safe([x + k / 10 * (y - x) for x, y in zip(A, B)], self.table_z) and (kin.safe(a, self.table_z) or (B is pts[-1] and k == 10)):
                    raise ValueError("this move would put the fingertips into the table or the plate")
                if self.extra and not self.extra([x + k / 10 * (y - x) for x, y in zip(A, B)]) and self.extra(a):
                    raise ValueError("this move would hit the box")
        far = sum(max(abs(x - y) for x, y in zip(A, B)) for A, B in zip(pts, pts[1:])); sag = self.sag; m = len(pts) - 1
        n = max(2, int(seconds * 50), math.ceil(1.5 * far / MAX_STEP))
        bad = lost = 0; t0 = time.monotonic()
        try:
            for k in range(1, n + 1):
                u = k / n; u = u * u * (3 - 2 * u)
                i = min(int(u * m), m - 1); f = u * m - i; self.goal = [x + f * (y - x) for x, y in zip(pts[i], pts[i + 1])]; self._send([g + s for g, s in zip(self.goal, sag)])
                self.check(); st = self._state()
                lost = lost + 1 if st is None else 0
                if st:
                    over = [j + 1 for j, (c, p) in enumerate(st) if abs(p - self.goal[j]) > lag[j] or abs(c) > push * self.limit]
                    bad = bad + 1 if over else 0
                if bad >= 10 or lost >= 10:
                    self.stop(); raise ArmStopped("lost contact with the motors" if lost else f"joint {over} is blocked or pushing hard; holding here")
                time.sleep(max(0, t0 + k * .02 - time.monotonic()))
        except KeyboardInterrupt:
            self.stop(); raise
        self._settle(list(q), exact)

    def _settle(self, q, exact, most=math.radians(5)):
        """Gravity makes the joints hang a little below what they were asked. Shift the command until they are really there,
        and start the next move with the same shift, so usually little is left to correct."""
        self.goal = q; t0 = time.monotonic(); last = self.joints(); tol = math.radians(.3 if exact else 2)
        for n in range(40):
            self.check(); time.sleep(.04); now = self.joints(); moving = max(abs(x - y) for x, y in zip(now, last)) > math.radians(.12); last = now
            e = [w - p for w, p in zip(q, now)]
            if not moving and (not exact or max(abs(x) for x in e[1:]) < tol and abs(e[0]) < math.radians(.5)): return
            if exact and not moving:
                self.sag = [0.0] + [max(-most, min(most, s + .9 * x)) for s, x in zip(self.sag[1:], e[1:])]
                self._send([g + s for g, s in zip(q, self.sag)]); time.sleep(.06)
            if not exact and max(abs(x) for x in e) < tol: return

    def check(self):
        """Someone pressed stop: hold here and give up the current action."""
        if self.cancel: self.stop(); raise ArmStopped("stopped by hand")

    def stop(self):
        """Hold where the arm is now."""
        self.goal = self.joints(); self.sag = [0.0] * 4; self._send(self.goal)

    def grip(self, opening, closed=None, opened=None):
        lo = self.grip_closed if closed is None else closed; hi = self.grip_open if opened is None else opened
        self.check(); a, b = s32(self.rd(GRIP, PRES, 4)), round(lo + opening * (hi - lo))
        for k in range(1, 13):
            self.wr(GRIP, GOAL, 4, round(a + (b - a) * k / 12)); time.sleep(.02)
        p = a
        for _ in range(25):                       # until the fingers stop moving
            time.sleep(.05); o, p = p, s32(self.rd(GRIP, PRES, 4))
            if abs(p - o) < 2 and abs(p - a) > 15: break
        p = s32(self.rd(GRIP, PRES, 4)); span = self.grip_open - self.grip_closed
        if abs(p - a) < 15 and abs(b - a) > 60: raise ArmStopped(f"the fingers are stuck at {p}")
        return opening < .3 and .1 * span < p - self.grip_closed < .92 * span
