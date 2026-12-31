"""Simulated arm on its 131 mm stand, with a table, a 25 mm red die and a camera over the gripper."""
import math, os, numpy as np, mujoco, cv2
HERE = os.path.dirname(os.path.abspath(__file__))
STAND = 0.131


class SimArm:
    real = False
    table_z = -STAND

    def __init__(self, die=(0.17, 0.0, 0.0), cam_err=(0, 0, 0), noise=0.0, seed=0):
        d = f"{HERE}/model/robotis_open_manipulator_x"
        s = mujoco.MjSpec.from_file(f"{d}/open_manipulator_x.xml")
        s.meshdir = f"{d}/assets"
        s.option.timestep = 0.002
        s.option.impratio = 10
        w = s.worldbody
        s.visual.global_.offwidth, s.visual.global_.offheight = 1280, 960
        for b in s.bodies:
            if b.name == "link1": b.pos = [-0.012, 0, 0]
        w.add_light(pos=[0.3, 0.3, 1.2], dir=[-.2, -.2, -1])
        w.add_light(pos=[0.2, -0.5, 1.0], dir=[0, .4, -1])
        w.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.7, .7, .01], pos=[0, 0, -STAND - .01], rgba=[.93, .9, .85, 1], friction=[.6, .005, .0001])
        w.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[.108, .0015, 0], pos=[-.055, 0, -.0016], rgba=[.05, .05, .05, 1])
        x, y, yaw = die
        b = w.add_body(name="die", pos=[x, y, -STAND + .0126], quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
        b.add_freejoint()
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.0125] * 3, mass=.015, rgba=[.85, .08, .08, 1], friction=[1, .01, .0001], condim=4)
        l5 = next(b for b in s.bodies if b.name == "link5")
        # camera: above the gripper, tilted towards the fingertips (guessed from the photo)
        t = math.radians(20) + cam_err[2]
        f = np.array([math.cos(t), 0, -math.sin(t)]); xax = np.array([0, -1, 0]); yax = np.cross(-f, xax)
        l5.add_camera(name="cam", pos=[.03 + cam_err[0], cam_err[1], .075], fovy=50, xyaxes=[*xax, *yax])
        for n, sgn in (("gripper_left", 1), ("gripper_right", -1)):
            g = next(b for b in s.bodies if b.name == n)
            for gg in g.geoms:
                if gg.contype: gg.contype = gg.conaffinity = 0
            # foam-covered fingertips
            g.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[.014, .003, .008], pos=[.042, -sgn * .008, 0], rgba=[.95, .95, .92, 1], friction=[1.5, .02, .001], condim=4)
        self.m = s.compile(); self.d = mujoco.MjData(self.m)
        # position gains: hold like the real servos do (small sag)
        self.r = mujoco.Renderer(self.m, 480, 640)
        self.noise, self.rng = noise, np.random.default_rng(seed)
        self.q0 = [0, -1.0, 0.9, 0.7]
        self.d.qpos[:4] = self.q0; self.d.ctrl[:4] = self.q0
        self.g = 0.0; mujoco.mj_forward(self.m, self.d); self._run(.3)

    def _run(self, t):
        for _ in range(int(t / self.m.opt.timestep)): mujoco.mj_step(self.m, self.d)

    def joints(self): return list(self.d.qpos[:4])

    def move(self, q, seconds):
        a = np.array(self.d.ctrl[:4]); n = max(2, int(seconds / .02))
        for i in range(1, n + 1):
            u = i / n; u = u * u * (3 - 2 * u)
            self.d.ctrl[:4] = a + u * (np.array(q) - a); self._run(.02)
        self._run(.25)

    def grip(self, opening):
        """opening 0 = closed, 1 = open. Returns True if something is held."""
        lo, hi = -0.01, 0.019
        a, b = float(self.d.ctrl[4]), lo + opening * (hi - lo)
        for i in range(25):
            self.d.ctrl[4] = a + (b - a) * (i + 1) / 25; self._run(.02)
        self._run(.3)
        return opening < .3 and self.d.qpos[4] - lo > .003

    def picture(self):
        self.r.update_scene(self.d, camera="cam"); im = cv2.cvtColor(self.r.render(), cv2.COLOR_RGB2BGR)
        if self.noise: im = np.clip(im + self.rng.normal(0, self.noise, im.shape), 0, 255).astype(np.uint8)
        return im

    def view(self):
        c = mujoco.MjvCamera(); c.lookat[:] = [.08, 0, -.03]; c.distance, c.azimuth, c.elevation = .75, 130, -18
        self.r.update_scene(self.d, camera=c); return cv2.cvtColor(self.r.render(), cv2.COLOR_RGB2BGR)

    def die_pos(self): return np.array(self.d.body("die").xpos)
    def put_die(self, x, y, yaw=0):
        a = self.m.joint(self.m.body("die").jntadr[0]).qposadr[0]
        self.d.qpos[a:a + 7] = [x, y, -STAND + .0128, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.d.qvel[:] = 0; self._run(.3)
