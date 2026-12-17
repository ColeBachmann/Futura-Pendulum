# Furuta Pendulum: physics-based control vs reinforcement learning

A rotary inverted (Furuta) pendulum built from scratch: a stepper motor swings a horizontal arm, and a free
pendulum on the end of the arm has to be swung up from hanging and balanced upright. I compare two ways
of controlling it, using the same PyBullet simulation for both, then run the physics-based controller on
the real rig.

- **Method 1, physics-based:** equations of motion derived with Lagrange's method, energy-pumping swing-up,
  a model-based observer, and LQR balance.
- **Method 2, reinforcement learning:** a Soft Actor-Critic (SAC) policy trained in simulation with
  realistic sensor noise and ±15 % randomised physical parameters.

**Status (Dec 2026):** on the real rig, the physics-based controller swings the pendulum up from
hanging, catches it in about 3 s, and balances it hands-free. It also recovers from taps.

<p align="center">
  <img src="media/swingup_and_balance.gif" width="320" alt="The rig swings the pendulum up from hanging and balances it upright">
</p>

## Hardware

| Part | What it does |
|---|---|
| ESP32 | Runs the 100 Hz control loop |
| NEMA 17 stepper + TMC2209 driver (1/16 microstepping, UART) | Drives the arm; the controller commands arm *acceleration*, which the ESP32 turns into a step rate |
| AS5600 magnetic encoder (12-bit, 0.088°) | Measures the pendulum angle over I2C |
| 3D-printed arm and pendulum | 100 mm arm; 77.5 mm, 8 g rod with an 11.5 g end mass (19.5 g total, swing period ≈ 0.49 s) |

**Sensorless homing:** at startup the arm drives into a single physical stop from both sides and uses the
TMC2209's StallGuard load reading to detect contact. The point opposite the stop becomes zero, which
gives a ±144° working range. The stall thresholds were tuned on the rig (the first guess triggered
falsely).

## How the physics-based controller works

1. **Model.** `furuta/dynamics.py` derives the nonlinear equations of motion symbolically and linearises
   them about upright. They match PyBullet to within about 1.5° over 4 s of forced motion, and the
   free-swing period matches to 0.03 %.
2. **Swing-up.** Energy pumping: push the arm in step with the pendulum's swing until its energy reaches
   the upright value. The version on the rig opens with a fixed +/−/+ move, pumps smoothly while pulling
   the arm back toward centre, then hands over to LQR once the pendulum is within 30° of upright.
3. **Observer.** A model-based state observer estimates the angular velocities from quantised encoder
   and step counts. Before it was added, LQR on finite-differenced encoder counts held the pendulum to
   only about 1.5° RMS.
4. **Balance.** Discrete LQR on the 4-state model (arm angle, pendulum angle and their rates). Gains
   come from `config.py`, so a new pendulum only needs new measurements.

## Simulation results: physics vs RL on my rig

20 seeds per scenario, using the measured pendulum parameters.

| Scenario | Method | Success | Time to upright (s) | RMS pendulum angle (°) | RMS arm angle (°) | Mean \|accel\| (rad/s²) |
|---|---|---|---|---|---|---|
| Swing-up | Physics (energy + LQR) | 100 % | 0.87 | 0.16 | 0.6 | 20.5 |
| Swing-up | RL (SAC) | 100 % | 0.59 | 0.17 | 11.0 | 42.1 |
| Parameters off by ±25 % | Physics | 90 % | 1.13 | 0.32 | 1.4 | 20.9 |
| Parameters off by ±25 % | RL | 100 % | 0.57 | 0.21 | 11.4 | 44.4 |
| Pushes of ±3 rad/s | Physics | 100 % | 0.87 | 0.14 | 0.5 | 20.7 |
| Pushes of ±3 rad/s | RL | 100 % | 0.59 | 0.19 | 11.3 | 42.0 |

| Physics (energy + LQR) | RL (SAC) |
|---|---|
| ![Physics controller in simulation](furuta/results_real/sim_physics.gif) | ![RL policy in simulation](furuta/results_real/sim_rl.gif) |

**What the comparison shows**

- **Both methods swing up and balance reliably** in simulation.
- **The physics method is gentler and keeps the arm centred.** It holds the arm to under 1° RMS and uses
  about half the motor acceleration, while the RL policy parks the arm about 11° off centre.
- **RL swings up faster and tolerates bad measurements better**, because it was trained on randomised
  parameters. The physics method's failures under mismatch all happen during swing-up, since the energy
  target depends on the measured inertia.
- **RL is tied to the hardware it was trained on.** When I added an end mass to the pendulum, the physics
  controller worked again just from the new numbers (100 % swing-up), but the trained RL policy dropped to
  0 % and had to be retrained.

## From simulation to the real rig

- **Bearing friction caused "hunting".** On the rig, the arm hunted back and forth between two spots
  while balancing. Simulation traced this to stick-slip friction in the pendulum bearing (no friction:
  0.4° arm swing; measured-level friction: about 7°). Retuning the gains only helped about 40 %, and
  friction compensation didn't help because the bearing sticks at zero speed. A small 50 Hz dither
  (about 0.03° of arm motion) keeps the bearing sliding and cut hunting from 7° to 0.3° in simulation.
- **Acceleration limits matter.** A 20° catch zone with a 150 rad/s² cap flung the arm on the real rig.
  The working settings are a 5° catch zone and a 50 rad/s² cap.
- **Timing budget.** In simulation the loop tolerates about 8 ms of motor delay but falls over at about
  20 ms, so the stepper library's forward planning is set to 4 ms.
- **Swing-up on the rig.** A purely open-loop, optimised trajectory either whipped the pendulum over the
  top or missed when the model was slightly off, so I dropped it for closed-loop energy pumping. The
  first attempts fell short, so I raised the default swing strength and made it adjustable live from the
  serial monitor. When an attempt misses, the arm returns to centre, waits for the pendulum to hang
  still, and tries again.

<p align="center">
  <img src="media/hand_start_balance.gif" width="320" alt="Pendulum lifted by hand to upright, then the controller takes over and balances it">
  <br><em>Balance mode: lift the pendulum to upright by hand and the controller takes over.</em>
</p>

### Videos

Full clips (compressed, no audio) are in [`media/`](media):

| Date | Clip | What it shows |
|---|---|---|
| Dec 15 | [IMG_1025](media/2026-12-15_IMG_1025_homing.mp4) | Arm homing |
| Dec 16 | [IMG_1029](media/2026-12-16_IMG_1029_balance_hunting.mp4) | Early balancing, with the arm hunting back and forth |
| Dec 16 | [IMG_1030](media/2026-12-16_IMG_1030_balance_hand_start.mp4) | Balance attempts, lifting the pendulum into the catch zone by hand |
| Dec 16 | [IMG_1031](media/2026-12-16_IMG_1031_first_balance_taps.mp4) | First hands-free balance, recovering from finger taps |
| Dec 16 | [IMG_1032](media/2026-12-16_IMG_1032_swingup_retries.mp4) | Swing-up attempts with automatic reset and retry |
| Dec 16 | [IMG_1033](media/2026-12-16_IMG_1033_swingup_and_balance.mp4) | Swing-up from hanging, caught and balanced |

## Repository layout

```
firmware/                 ESP32 Arduino sketches
  balance/                homing + pendulum zeroing + LQR balance + swing-up (main sketch)
  homing_stallguard/      sensorless StallGuard homing (working version)
  homing/                 earlier homing attempt, superseded
  stallguard_test/        reads StallGuard values to tune the stall threshold
  stepper_test/           motion tests that measure max acceleration and speed
  stepper_lr/             jog the arm 10° left / right
  encoder_test/           AS5600 pendulum encoder check
  i2c_finder/             I2C bus scan
furuta/                   simulation and controller design (Python)
  config.py               all physical parameters (the only file you edit)
  dynamics.py             symbolic equations of motion + linearisation
  sim_env.py              PyBullet model wrapped as a Gymnasium environment
  verify_model.py         checks the derived equations against PyBullet
  physics_controller.py   Method 1: energy swing-up, observer, LQR; prints gains for the ESP32
  train_rl.py             Method 2: SAC training
  select_model.py         picks the most robust RL checkpoint
  compare.py              head-to-head comparison, writes results*/
  models/rl_policy.zip    trained policy for the current pendulum
  results_real/           comparison on my measured pendulum
  results/, results_tipmass/   earlier comparisons (placeholder parameters, added end mass)
  README.md               detailed notes: setup, measuring the rig, wiring, tuning log
media/                    videos of the real rig and the README GIFs
```

## Running the simulation

```bash
cd furuta
python3.11 -m venv .venv && source .venv/bin/activate     # PyBullet has no wheels for 3.13 yet
pip install pybullet gymnasium stable-baselines3 torch sympy scipy matplotlib imageio
python verify_model.py           # equations of motion vs PyBullet
python physics_controller.py     # LQR gains + C header for the ESP32
python compare.py --model models/rl_policy.zip --trials 20 --gifs
```

Full workflow, RL training commands, how to measure each parameter, the wiring, and the tuning notes
are in [`furuta/README.md`](furuta/README.md).

## Firmware

Arduino IDE with the ESP32 core, plus the **TMCStepper** (teemuatlut) and **FastAccelStepper** (gin66)
libraries. Open `firmware/balance/balance.ino`, upload, and use the Serial Monitor at 115200 baud:

| Key | Action |
|---|---|
| `c` | Sign check: nothing moves, prints which way the arm would push |
| `b` | Arm balancing, then lift the pendulum slowly to upright and let go |
| `u` | Swing-up attempt (retries up to 5 times) |
| `[` / `]` | Weaker / stronger swing-up |
| `+` / `-` | More / less dither while balancing |
| `g` | Switch gain set |
| any key | Stop |

Pinout: STEP GPIO18, DIR GPIO19, EN GPIO23 (LOW = on), TMC2209 UART on GPIO16/17, AS5600 SDA GPIO22 /
SCL GPIO21.

## Next steps

- Measure how often swing-up succeeds on the first attempt, and log the real rig's angles to compare
  with simulation
- Measure the pendulum's swing period and bearing friction and feed them back into `config.py`
- Try the RL policy on the real hardware
