"""
PyBullet simulation of the rotary inverted pendulum, wrapped as a Gymnasium env so the SAME
simulator is used by the physics-driven controller and by the RL agent.

Realism built in:
  * arm is driven like a stepper: commanded acceleration -> integrated velocity, clipped to
    max_accel / max_speed, tracked by a stiff velocity motor (reports the torque it needed)
  * arm position measured by step count (quantised to microstep size)
  * pendulum angle measured by a quantised encoder, velocity from finite differences + low-pass
  * viscous + dry friction at the pendulum bearing
  * optional domain randomisation of the physical parameters, optional "kick" disturbances
"""
import math
import os
import tempfile
from dataclasses import replace

import gymnasium as gym
import numpy as np
import pybullet as pb

from config import PendulumParams


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def make_urdf(p: PendulumParams) -> str:
    r, L, l = p.arm_length, p.rod_length, p.l
    d, rt = p.tip_distance, max(p.tip_radius, 0.004)
    arm_izz = max(p.J_arm - p.arm_mass * (r / 2) ** 2, 1e-7)
    return f"""<?xml version="1.0"?>
<robot name="furuta">
  <link name="base">
    <inertial><mass value="5"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 0.1"/><geometry><cylinder radius="0.03" length="0.2"/></geometry>
      <material name="grey"><color rgba="0.4 0.4 0.4 1"/></material></visual>
  </link>
  <link name="arm">
    <inertial><origin xyz="{r/2} 0 0"/><mass value="{p.arm_mass}"/>
      <inertia ixx="1e-7" iyy="{arm_izz}" izz="{arm_izz}" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="{r/2} 0 0"/><geometry><box size="{r} 0.015 0.015"/></geometry>
      <material name="blue"><color rgba="0.15 0.35 0.8 1"/></material></visual>
  </link>
  <link name="pendulum">
    <inertial><origin xyz="0 0 {l}"/><mass value="{p.pend_mass}"/>
      <inertia ixx="{p.J_com}" iyy="{p.J_com}" izz="{p.J_axial}" ixy="0" ixz="0" iyz="0"/></inertial>
    <visual><origin xyz="0 0 {L/2}"/><geometry><cylinder radius="0.004" length="{L}"/></geometry>
      <material name="red"><color rgba="0.85 0.2 0.15 1"/></material></visual>
    <visual><origin xyz="0 0 {d}"/><geometry><sphere radius="{rt}"/></geometry>
      <material name="dark"><color rgba="0.2 0.2 0.2 1"/></material></visual>
  </link>
  <joint name="arm_joint" type="continuous">
    <parent link="base"/><child link="arm"/><origin xyz="0 0 0.2"/><axis xyz="0 0 1"/>
  </joint>
  <joint name="pend_joint" type="continuous">
    <parent link="arm"/><child link="pendulum"/><origin xyz="{r} 0 0"/><axis xyz="1 0 0"/>
  </joint>
</robot>"""


class FurutaEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"]}
    ARM, PEND = 0, 1

    def __init__(self, params: PendulumParams | None = None, randomize: float = 0.0,
                 episode_s: float = 8.0, start: str = "down", sensor_realism: bool = True,
                 kicks: list | None = None, random_kicks: bool = False, render_mode=None,
                 w_theta: float = 0.1):
        super().__init__()
        self.nominal = params or PendulumParams()
        self.randomize = randomize
        self.episode_s = episode_s
        self.start = start
        self.sensor_realism = sensor_realism
        self.kicks = kicks or []            # list of (time_s, delta_alpha_dot rad/s)
        self.random_kicks = random_kicks
        self.render_mode = render_mode
        self.w_theta = w_theta              # reward weight on keeping the arm centred
        self.client = pb.connect(pb.DIRECT)
        self._urdf_path = os.path.join(tempfile.gettempdir(), f"furuta_{os.getpid()}_{id(self)}.urdf")
        self.action_space = gym.spaces.Box(-1.0, 1.0, (1,), np.float32)
        # obs: cos a, sin a, theta/pi, theta_d/max_speed, alpha_d/20, last action
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (6,), np.float32)
        self.p = self.nominal

    # ------------------------------------------------------------------ setup
    def _sample_params(self):
        f = self.randomize
        if f <= 0:
            return self.nominal
        u = lambda: self.np_random.uniform(1 - f, 1 + f)
        p = self.nominal
        return replace(p, arm_length=p.arm_length * u(),
                       rod_length=p.rod_length * u(), rod_mass=p.rod_mass * u(),
                       tip_mass=p.tip_mass * u(), tip_distance=p.tip_distance * u(),
                       pend_com=None, pend_period=None,
                       pend_inertia_com=None if p.pend_inertia_com is None and p.pend_period is None
                       else p.J_com * u(),
                       pend_damping=p.pend_damping * self.np_random.uniform(0.2, 3.0),
                       pend_coulomb=p.pend_coulomb * self.np_random.uniform(0.2, 3.0),
                       max_accel=p.max_accel * u())

    def _build(self):
        c = self.client
        pb.resetSimulation(physicsClientId=c)
        pb.setGravity(0, 0, -self.p.g, physicsClientId=c)
        pb.setTimeStep(1.0 / self.p.sim_hz, physicsClientId=c)
        with open(self._urdf_path, "w") as f:
            f.write(make_urdf(self.p))
        self.robot = pb.loadURDF(self._urdf_path, useFixedBase=True, flags=pb.URDF_USE_INERTIA_FROM_FILE,
                                 physicsClientId=c)
        for link in (-1, 0, 1):
            pb.changeDynamics(self.robot, link, linearDamping=0, angularDamping=0, physicsClientId=c)
        pb.changeDynamics(self.robot, self.PEND, jointDamping=self.p.pend_damping, physicsClientId=c)
        pb.changeDynamics(self.robot, self.ARM, jointDamping=0, physicsClientId=c)
        # dry friction on pendulum bearing: zero-velocity motor with small max force
        pb.setJointMotorControl2(self.robot, self.PEND, pb.VELOCITY_CONTROL, targetVelocity=0,
                                 force=self.p.pend_coulomb, physicsClientId=c)

    # ------------------------------------------------------------------ gym api
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        self.p = options.get("params") or self._sample_params()
        self._build()
        if "alpha0" in options:
            a0 = options["alpha0"]
        elif self.start == "down":
            a0 = math.pi + self.np_random.uniform(-0.05, 0.05)
        elif self.start == "mixed" and self.np_random.random() < 0.5:
            a0 = math.pi + self.np_random.uniform(-0.05, 0.05)
        elif self.start == "up":
            a0 = self.np_random.uniform(-0.1, 0.1)
        else:  # anywhere (good for RL exploration)
            a0 = self.np_random.uniform(-math.pi, math.pi)
        ad0 = options.get("alpha_d0", self.np_random.uniform(-2, 2) if self.start in ("random", "mixed") and abs(wrap(a0)) < 3.0 else 0.0)
        pb.resetJointState(self.robot, self.ARM, 0.0, 0.0, physicsClientId=self.client)
        pb.resetJointState(self.robot, self.PEND, a0, ad0, physicsClientId=self.client)
        self.t = 0.0
        self.w_cmd = 0.0
        self.last_u = 0.0
        self.max_torque = 0.0
        self._pending_kicks = sorted(options.get("kicks", self.kicks))
        if self.random_kicks:
            self._pending_kicks = sorted(self._pending_kicks + [
                (self.np_random.uniform(2, self.episode_s), self.np_random.uniform(-3, 3))])
        th, al, thd, ald = self.true_state()
        self._a_meas_prev = self._quant(al, self.p.encoder_resolution)
        self._ad_filt = 0.0
        self._update_measurement()
        return self._obs(), {}

    def step(self, action):
        u = float(np.clip(action[0], -1, 1)) * self.p.max_accel
        self.apply_accel(u)
        th, al, thd, ald = self.true_state()
        terminated = abs(th) > self.p.arm_limit
        truncated = self.t >= self.episode_s - 1e-9
        reward = self._reward(u)
        if terminated:
            reward -= 50.0
        info = dict(true_state=np.array([th, al, thd, ald]), meas_state=self.meas.copy(),
                    u=u, torque=self.max_torque, t=self.t)
        return self._obs(), reward, terminated, truncated, info

    def apply_accel(self, u):
        """Apply arm acceleration u (rad/s^2) for one control period."""
        p, c = self.p, self.client
        u = float(np.clip(u, -p.max_accel, p.max_accel))
        n = int(round(p.sim_hz / p.control_hz))
        h = 1.0 / p.sim_hz
        for _ in range(n):
            self.w_cmd = float(np.clip(self.w_cmd + u * h, -p.max_speed, p.max_speed))
            pb.setJointMotorControl2(self.robot, self.ARM, pb.VELOCITY_CONTROL,
                                     targetVelocity=self.w_cmd, force=50.0, physicsClientId=c)
            pb.stepSimulation(physicsClientId=c)
            self.t += h
            while self._pending_kicks and self._pending_kicks[0][0] <= self.t:
                _, dv = self._pending_kicks.pop(0)
                a, ad = pb.getJointState(self.robot, self.PEND, physicsClientId=c)[:2]
                pb.resetJointState(self.robot, self.PEND, a, ad + dv, physicsClientId=c)
        self.max_torque = max(self.max_torque,
                              abs(pb.getJointState(self.robot, self.ARM, physicsClientId=c)[3]))
        self.last_u = u
        self._update_measurement()

    # ------------------------------------------------------------------ state
    def true_state(self):
        th, thd = pb.getJointState(self.robot, self.ARM, physicsClientId=self.client)[:2]
        al, ald = pb.getJointState(self.robot, self.PEND, physicsClientId=self.client)[:2]
        return th, wrap(al), thd, ald

    @staticmethod
    def _quant(x, res):
        return round(x / res) * res

    def _update_measurement(self):
        th, al, thd, ald = self.true_state()
        if not self.sensor_realism:
            self.meas = np.array([th, al, thd, ald])
            return
        p = self.p
        th_m = self._quant(th, p.stepper_resolution)     # step counter
        al_m = self._quant(al, p.encoder_resolution)     # encoder counts
        raw = wrap(al_m - self._a_meas_prev) / p.dt
        self._a_meas_prev = al_m
        self._ad_filt += 0.6 * (raw - self._ad_filt)     # 1st-order low-pass (~ 15 Hz at 100 Hz)
        self.meas = np.array([th_m, wrap(al_m), self.w_cmd, self._ad_filt])

    def measured_state(self):
        return self.meas.copy()

    def _obs(self):
        th, al, thd, ald = self.meas
        return np.array([math.cos(al), math.sin(al), th / math.pi, thd / self.p.max_speed,
                         ald / 20.0, self.last_u / self.p.max_accel], dtype=np.float32)

    def _reward(self, u):
        th, al, thd, ald = self.meas
        up = (1 + math.cos(al)) / 2
        r = up ** 2 * (1 - 0.6 * min(1.0, (ald / 8.0) ** 2))      # upright, but not by spinning through it
        if math.cos(al) > math.cos(math.radians(12)) and abs(ald) < 2.0:
            r += 1.0                                               # bonus for actually balancing
        return (r
                - self.w_theta * (th / math.pi) ** 2
                - 0.01 * (thd / self.p.max_speed) ** 2
                - 0.01 * (u / self.p.max_accel) ** 2)

    # ------------------------------------------------------------------ render
    def render(self, w=480, h=360):
        tip = np.array([0.05, 0, 0.27])
        view = pb.computeViewMatrixFromYawPitchRoll(tip, 0.75, 35, -20, 0, 2, physicsClientId=self.client)
        proj = pb.computeProjectionMatrixFOV(50, w / h, 0.01, 5, physicsClientId=self.client)
        img = pb.getCameraImage(w, h, view, proj, renderer=pb.ER_TINY_RENDERER, physicsClientId=self.client)
        return np.reshape(img[2], (h, w, 4))[:, :, :3].astype(np.uint8)

    def close(self):
        try:
            pb.disconnect(self.client)
            os.remove(self._urdf_path)
        except Exception:
            pass
