"""
METHOD 2 - reinforcement learning (Soft Actor-Critic) trained directly in the PyBullet sim.

The agent sees ONLY what the ESP32 would see (quantised step count, quantised encoder, filtered
velocity, last command) and outputs an arm acceleration. Physical parameters are randomised
+/-15 % every episode (domain randomisation) so the policy does not over-fit to the placeholder
measurements - this is what gives it a chance on the real rig.

    python train_rl.py --steps 400000          # ~20-30 min on 2 CPU cores
The policy is a 2x64 MLP (~5k weights): small enough to run on an ESP32 later.
"""
import argparse
import os

import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import CheckpointCallback, EvalCallback
from stable_baselines3.common.monitor import Monitor

from config import PendulumParams
from sim_env import FurutaEnv


def make_env(randomize=0.15, start="mixed", seed=0, **kw):
    env = Monitor(FurutaEnv(PendulumParams(), randomize=randomize, start=start, episode_s=8.0, **kw))
    env.reset(seed=seed)
    return env


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=400_000)
    ap.add_argument("--out", default="models")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--gamma", type=float, default=0.99)
    ap.add_argument("--init", default=None, help="fine-tune from this saved model")
    ap.add_argument("--w-theta", type=float, default=0.1, help="arm-centring reward weight")
    args = ap.parse_args()
    torch.set_num_threads(1)
    os.makedirs(args.out, exist_ok=True)

    env = make_env(seed=args.seed, w_theta=args.w_theta)
    eval_env = make_env(randomize=0.0, start="down", seed=123, w_theta=args.w_theta)
    model = SAC("MlpPolicy", env, seed=args.seed, verbose=0,
                policy_kwargs=dict(net_arch=[64, 64]),
                learning_rate=3e-4, buffer_size=300_000, batch_size=256,
                gamma=args.gamma, tau=0.005, learning_starts=5_000, train_freq=2, gradient_steps=1,
                use_sde=False)
    if args.init:   # stage 2: keep the learned swing-up, now also insist on a centred arm
        model = SAC.load(args.init, env=env, device="cpu", learning_starts=5_000)
    cbs = [EvalCallback(eval_env, n_eval_episodes=3, eval_freq=20_000, deterministic=True,
                        best_model_save_path=args.out, log_path=args.out, verbose=1),
           CheckpointCallback(50_000, args.out, name_prefix="sac")]
    model.learn(args.steps, callback=cbs, progress_bar=False)
    model.save(os.path.join(args.out, "sac_final"))
    print("done")
