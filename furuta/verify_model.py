"""
Proves the hand-derived equations of motion match PyBullet: drive the arm with the same
acceleration profile in both and compare the pendulum response. Also checks free-swing period.
"""
import math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from config import PendulumParams
from dynamics import FurutaModel
from sim_env import FurutaEnv


def run(p: PendulumParams, T=4.0, alpha0=math.pi - 0.3, coulomb=False, out="results/verify_model.png"):
    if not coulomb:
        p = PendulumParams(**{**p.__dict__, "pend_coulomb": 0.0})
    env = FurutaEnv(p, sensor_realism=False, episode_s=T)
    env.reset(options={"alpha0": alpha0})
    model = FurutaModel(p)
    profile = lambda t: 30 * math.sin(2 * math.pi * 1.2 * t) * (t < 2.5)   # arm accel, rad/s^2
    x = np.array([0, alpha0, 0, 0], float)
    h = 1 / p.sim_hz
    n_sub = int(p.sim_hz / p.control_hz)
    ts, sim_a, mod_a = [], [], []
    for k in range(int(T * p.control_hz)):
        u = profile(k * p.dt)
        env.apply_accel(u)
        for _ in range(n_sub):  # RK4 at physics rate with same u
            k1 = model.deriv(x, u); k2 = model.deriv(x + h / 2 * k1, u)
            k3 = model.deriv(x + h / 2 * k2, u); k4 = model.deriv(x + h * k3, u)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        ts.append(env.t); sim_a.append(env.true_state()[1]); mod_a.append(math.atan2(math.sin(x[1]), math.cos(x[1])))
    env.close()
    sim_a, mod_a = np.unwrap(sim_a), np.unwrap(mod_a)
    err = np.degrees(np.abs(sim_a - mod_a))
    fig, ax = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
    ax[0].plot(ts, np.degrees(sim_a), label="PyBullet")
    ax[0].plot(ts, np.degrees(mod_a), "--", label="Derived EOM")
    ax[0].set_ylabel("alpha (deg)"); ax[0].legend()
    ax[1].plot(ts, err); ax[1].set_ylabel("|error| (deg)"); ax[1].set_xlabel("t (s)")
    fig.suptitle("Equations of motion vs PyBullet, same arm-acceleration input")
    fig.tight_layout(); fig.savefig(out, dpi=120)
    return err.max()


def free_period(p: PendulumParams):
    p = PendulumParams(**{**p.__dict__, "pend_coulomb": 0.0, "pend_damping": 0.0})
    env = FurutaEnv(p, sensor_realism=False, episode_s=5)
    env.reset(options={"alpha0": math.pi - 0.05})
    a, ts = [], []
    for _ in range(500):
        env.apply_accel(0.0); a.append(env.true_state()[1]); ts.append(env.t)
    env.close()
    s = np.sign(np.array([math.sin(v) for v in a]))
    zc = np.array(ts)[1:][np.diff(s) != 0]
    return 2 * np.mean(np.diff(zc))


if __name__ == "__main__":
    import os; os.makedirs("results", exist_ok=True)
    p = PendulumParams()
    print(f"max |alpha_sim - alpha_model| over 4 s: {run(p):.3f} deg")
    Tsim = free_period(p)
    Tth = 2 * math.pi * math.sqrt(p.J_pivot / (p.pend_mass * p.g * p.l))
    print(f"small-swing period: sim {Tsim:.4f} s, theory {Tth:.4f} s")
