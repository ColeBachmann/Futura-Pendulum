"""Pick the most robust RL checkpoint: evaluate candidates on held-out mismatched-parameter
and kick episodes (NOT the training/eval distribution), copy the winner to models/rl_policy.zip."""
import glob, os, shutil, sys
import numpy as np
from compare import RLAgent, episode, metrics, perturbed, PendulumParams

p0 = PendulumParams()
pattern = sys.argv[1] if len(sys.argv) > 1 else "models_*"
cands = sorted(glob.glob(f"{pattern}/best_model.zip") + glob.glob(f"{pattern}/sac_final.zip")
               + glob.glob(f"{pattern}/sac_*_steps.zip"))
scores = []
for c in cands:
    ag, rng, ms = RLAgent(c), np.random.default_rng(99), []
    for i in range(8):
        ms.append(metrics(*episode(ag, perturbed(p0, rng, 0.25), 500 + i)[:3]))
    for i in range(4):
        ms.append(metrics(*episode(ag, p0, 600 + i, kicks=[(5.0, 3.0 * (-1) ** i), (7.0, -3.0)])[:3]))
    sr = np.mean([m["success"] for m in ms]); th = np.nanmean([m["rms_theta_deg"] for m in ms])
    scores.append((sr, -th, c)); print(f"{c:40s} success {sr:.2f}  rms arm {th:.1f} deg", flush=True)
# an arm parked far off-centre will wrap the encoder cable on the real rig -> require < 45 deg RMS
ok = [s for s in scores if -s[1] < 45] or scores
best = max(ok)
os.makedirs("models", exist_ok=True)
shutil.copy(best[2], "models/rl_policy.zip")
print("selected", best[2])
