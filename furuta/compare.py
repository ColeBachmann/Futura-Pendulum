"""
Head-to-head evaluation of the two methods in the same PyBullet simulator.

Scenarios (each run over many random seeds):
  nominal      swing-up from hanging, sim params = the params the controllers were designed for
  mismatch     sim params randomly off by up to +/-25 % (beyond RL's +/-15 % training range);
               the physics controller still uses the NOMINAL model -> tests robustness to bad measurements
  kicks        nominal, plus two hard pushes on the pendulum (+/-3 rad/s) at t = 5 s and 7 s
  balance      start near upright (+/-8 deg) -> steady-state precision only

Run:   python compare.py --model models/best_model.zip --trials 20
Writes results/summary.md, results/*.png, results/*.gif
"""
import argparse
import json
import math
import os
from dataclasses import replace

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from config import PendulumParams
from physics_controller import PhysicsController
from sim_env import FurutaEnv

UP_TOL = math.radians(10)
T_EP = 12.0


class PhysicsAgent:
    name = "Physics (energy + LQR)"

    def __init__(self, p):
        self.c = PhysicsController(p)
        self.p = p

    def reset(self):
        self.c.reset()

    def act(self, env, obs):
        return np.array([self.c(env.measured_state()) / self.p.max_accel])


class RLAgent:
    name = "RL (SAC)"

    def __init__(self, path):
        from stable_baselines3 import SAC
        self.m = SAC.load(path, device="cpu")

    def reset(self):
        pass

    def act(self, env, obs):
        return self.m.predict(obs, deterministic=True)[0]


def perturbed(p: PendulumParams, rng, f):
    u = lambda: rng.uniform(1 - f, 1 + f)
    return replace(p, arm_length=p.arm_length * u(),
                   rod_length=p.rod_length * u(), rod_mass=p.rod_mass * u(),
                   tip_mass=p.tip_mass * u(), tip_distance=p.tip_distance * u(),
                   pend_com=None, pend_period=None,
                   pend_inertia_com=None if p.pend_inertia_com is None and p.pend_period is None
                   else p.J_com * u(),
                   pend_damping=p.pend_damping * rng.uniform(0.3, 3),
                   pend_coulomb=p.pend_coulomb * rng.uniform(0.3, 3))


def episode(agent, p_true, seed, start="down", kicks=None, frames=False):
    env = FurutaEnv(p_true, start=start, episode_s=T_EP, kicks=kicks or [])
    obs, _ = env.reset(seed=seed, options={"params": p_true,
                                           **({"alpha0": np.random.default_rng(seed).uniform(-0.14, 0.14)}
                                              if start == "up" else {})})
    agent.reset()
    log, imgs = [], []
    done = False
    while not done:
        a = agent.act(env, obs)
        obs, r, term, trunc, info = env.step(a)
        log.append([info["t"], *info["true_state"], info["u"]])
        if frames and len(log) % 4 == 0:
            imgs.append(env.render())
        done = term or trunc
    torque = env.max_torque
    env.close()
    log = np.array(log)
    return log, term, torque, imgs


def metrics(log, failed, torque, last=3.0):
    t, th, al, u = log[:, 0], log[:, 1], log[:, 2], log[:, 5]
    bad = np.abs(al) > UP_TOL
    idx = np.where(bad)[0]
    t_up = 0.0 if len(idx) == 0 else (t[idx[-1] + 1] if idx[-1] + 1 < len(t) else np.inf)
    tail = t >= t[-1] - last
    success = (not failed) and t_up <= t[-1] - last
    return dict(success=bool(success), t_up=float(t_up) if success else np.nan,
                rms_alpha_deg=float(np.degrees(np.sqrt(np.mean(al[tail] ** 2)))) if success else np.nan,
                rms_theta_deg=float(np.degrees(np.sqrt(np.mean(th[tail] ** 2)))) if success else np.nan,
                max_theta_deg=float(np.degrees(np.abs(th).max())),
                mean_abs_u=float(np.mean(np.abs(u))), torque=float(torque))


def run_all(agents, trials, outdir):
    p0 = PendulumParams()
    rng = np.random.default_rng(7)
    scen = {
        "nominal": [dict(p=p0, start="down") for _ in range(trials)],
        "mismatch": [dict(p=perturbed(p0, rng, 0.25), start="down") for _ in range(trials)],
        "kicks": [dict(p=p0, start="down", kicks=[(5.0, float(rng.choice([-3, 3]))),
                                                  (7.0, float(rng.choice([-3, 3])))]) for _ in range(trials)],
        "balance": [dict(p=p0, start="up") for _ in range(trials)],
    }
    results, traces = {}, {}
    for sname, cases in scen.items():
        for ag in agents:
            ms = []
            for i, c in enumerate(cases):
                log, failed, tq, _ = episode(ag, c["p"], seed=1000 + i, start=c["start"], kicks=c.get("kicks"))
                ms.append(metrics(log, failed, tq))
                if i == 0:
                    traces[(sname, ag.name)] = log
            results[(sname, ag.name)] = ms
            sr = np.mean([m["success"] for m in ms])
            print(f"{sname:9s} {ag.name:24s} success {sr*100:5.1f}%")
    return scen, results, traces


def summarise(agents, results, outdir):
    def agg(ms, k, fn=np.nanmedian):
        v = [m[k] for m in ms]
        v = [x for x in v if not (isinstance(x, float) and math.isnan(x))]
        return fn(v) if v else float("nan")
    rows = ["| Scenario | Method | Success | Time until stays upright (s, median) | RMS pendulum angle (deg) | RMS arm angle (deg) | Max arm travel (deg) | Mean |accel| (rad/s²) | Peak motor torque (N·m) |",
            "|---|---|---|---|---|---|---|---|---|"]
    table = {}
    for (s, a), ms in results.items():
        r = dict(success=100 * np.mean([m["success"] for m in ms]), t_up=agg(ms, "t_up"),
                 rms_a=agg(ms, "rms_alpha_deg"), rms_t=agg(ms, "rms_theta_deg"),
                 max_t=agg(ms, "max_theta_deg"), u=agg(ms, "mean_abs_u"), tq=agg(ms, "torque", np.nanmax))
        table[f"{s}|{a}"] = r
        rows.append(f"| {s} | {a} | {r['success']:.0f}% | {r['t_up']:.2f} | {r['rms_a']:.2f} | {r['rms_t']:.1f} | "
                    f"{r['max_t']:.0f} | {r['u']:.1f} | {r['tq']:.3f} |")
    md = "\n".join(rows)
    with open(os.path.join(outdir, "summary.md"), "w") as f:
        f.write("# Physics vs RL - PyBullet comparison\n\n" + md + "\n")
    with open(os.path.join(outdir, "summary.json"), "w") as f:
        json.dump(table, f, indent=1)
    print(md)
    return table


def plot_traces(agents, traces, outdir):
    for sname in ["nominal", "kicks", "mismatch"]:
        fig, ax = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
        for ag, col in zip(agents, ["#2a6fdb", "#e0662a"]):
            log = traces.get((sname, ag.name))
            if log is None:
                continue
            ax[0].plot(log[:, 0], np.degrees(log[:, 2]), color=col, label=ag.name)
            ax[1].plot(log[:, 0], np.degrees(log[:, 1]), color=col)
            ax[2].plot(log[:, 0], log[:, 5], color=col, lw=0.8)
        ax[0].axhspan(-10, 10, color="0.9"); ax[0].set_ylabel("pendulum α (deg)\n0 = upright"); ax[0].legend()
        ax[1].set_ylabel("arm θ (deg)"); ax[2].set_ylabel("arm accel (rad/s²)"); ax[2].set_xlabel("time (s)")
        fig.suptitle(f"Scenario: {sname}")
        fig.tight_layout(); fig.savefig(os.path.join(outdir, f"trace_{sname}.png"), dpi=110); plt.close(fig)


def plot_bars(agents, table, outdir):
    scen = ["nominal", "mismatch", "kicks", "balance"]
    fig, ax = plt.subplots(1, 3, figsize=(13, 3.8))
    w = 0.38
    for j, (key, lab) in enumerate([("success", "Success rate (%)"), ("t_up", "Time until it stays within 10° of upright (s)"),
                                    ("rms_a", "RMS pendulum angle when balanced (deg)")]):
        for i, (ag, col) in enumerate(zip(agents, ["#2a6fdb", "#e0662a"])):
            vals = [table[f"{s}|{ag.name}"][key] if not (key == "t_up" and s == "balance") else 0 for s in scen]
            ax[j].bar(np.arange(4) + (i - 0.5) * w, vals, w, color=col, label=ag.name)
        ax[j].set_xticks(range(4)); ax[j].set_xticklabels(scen); ax[j].set_title(lab, fontsize=10)
    ax[0].legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(outdir, "comparison_bars.png"), dpi=110); plt.close(fig)


def save_gifs(agents, outdir):
    import imageio.v2 as imageio
    for ag in agents:
        _, _, _, imgs = episode(ag, PendulumParams(), seed=1000, start="down", frames=True)
        fn = os.path.join(outdir, f"sim_{'physics' if isinstance(ag, PhysicsAgent) else 'rl'}.gif")
        imageio.mimsave(fn, imgs, duration=0.04, loop=0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--replot", action="store_true", help="redraw bars from results/summary.json")
    ap.add_argument("--model", default="models/best_model.zip")
    ap.add_argument("--trials", type=int, default=20)
    ap.add_argument("--out", default="results")
    ap.add_argument("--gifs", action="store_true")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    if args.replot:
        class _A: pass
        ags = [_A(), _A()]; ags[0].name, ags[1].name = PhysicsAgent.name, RLAgent.name
        plot_bars(ags, json.load(open(os.path.join(args.out, "summary.json"))), args.out)
        raise SystemExit
    agents = [PhysicsAgent(PendulumParams())]
    if os.path.exists(args.model):
        agents.append(RLAgent(args.model))
    else:
        print(f"(no RL model at {args.model} - comparing physics controller only)")
    _, results, traces = run_all(agents, args.trials, args.out)
    table = summarise(agents, results, args.out)
    plot_traces(agents, traces, args.out)
    if len(agents) == 2:
        plot_bars(agents, table, args.out)
    if args.gifs:
        save_gifs(agents, args.out)
