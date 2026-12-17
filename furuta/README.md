# Futura Pendulum — physics-driven vs reinforcement-learning control

Rotary inverted (Furuta) pendulum: a stepper motor swings a horizontal arm, a free pendulum on
the end of the arm is read by a rotary encoder. Two controllers swing the pendulum up from
hanging and balance it, and both are tested in the same PyBullet simulation.

## Setup

```bash
python3.11 -m venv .venv && source .venv/bin/activate     # PyBullet has no wheels for 3.13 yet
pip install pybullet gymnasium stable-baselines3 torch sympy scipy matplotlib imageio
```

## Files

| File | What it does |
|---|---|
| `config.py` | **All physical parameters: the only file you edit.** Values marked `# MEASURE` are placeholders. |
| `dynamics.py` | Derives the equations of motion symbolically (Lagrange), then linearises them for LQR. |
| `sim_env.py` | PyBullet model built from `config.py`, wrapped as a Gymnasium env. Models the stepper (acceleration-commanded, speed/accel limits), encoder and step-count quantisation, filtered velocity, bearing friction, parameter randomisation and push disturbances. |
| `verify_model.py` | Checks that the derived equations match PyBullet (same input, compares pendulum response and swing period). |
| `physics_controller.py` | **Method 1:** energy-pumping swing-up, model-based observer and LQR balance. `c_header()` prints gains for the ESP32. |
| `train_rl.py` | **Method 2:** Soft Actor-Critic trained in the sim on sensor-realistic observations with ±15 % parameter randomisation. |
| `select_model.py` | Picks the most robust RL checkpoint using held-out tests. |
| `compare.py` | Runs both methods head-to-head over 4 scenarios × N seeds and writes `results/`. |

## Workflow

```bash
python config.py                 # sanity-check derived numbers (inertia, natural frequency, resolutions)
python verify_model.py           # EOM vs PyBullet  -> results/verify_model.png
python physics_controller.py     # LQR gains + C header for the ESP32
python train_rl.py --steps 600000 --out models_a                     # stage 1 (~1 h on 2 cores)
python train_rl.py --steps 150000 --init models_a/best_model.zip --w-theta 1.0 --out models_a2   # stage 2: centre the arm
python select_model.py           # -> models/rl_policy.zip
python compare.py --model models/rl_policy.zip --trials 20 --gifs
```

After you put real measurements into `config.py`, run the whole workflow again. The LQR is
recomputed automatically. The RL policy should be fine-tuned (stage 2 with `--init`) on the new parameters.

## Measuring the rig (what goes in `config.py`)

1. **arm_length**: distance from the motor shaft centre to the plane the pendulum swings in.
2. **rod_length / rod_mass**: the bare rod, from the pivot to its far end, and its weight on its own.
3. **tip_mass**: the added end mass. **tip_distance**: from the pivot to the *centre of mass* of the end
   mass (this is the "pendulum length"). **tip_radius**: the end mass's radius (it only has a small effect).
   The code combines rod + end mass into the total mass, the pendulum's centre of mass, and its inertia
   (`python config.py` prints them, along with the predicted swing period).
4. **pend_period** (recommended as a check): with the arm locked, swing the pendulum gently (under 10°), time 20
   swings and divide by 20. Compare with the period `python config.py` predicts. If they differ by more than
   a few %, enter your measured period here and it will override the computed inertia (it captures
   hubs, set screws and the encoder shaft you didn't weigh).
5. **pend_damping / pend_coulomb**: release the pendulum from about 30° and log the encoder. Exponential
   decay of the amplitude gives the viscous part; a linear decay gives the dry friction.
6. **max_accel / max_speed**: increase these on the real stepper until it skips steps, then use about 70 % of that.
7. **encoder_cpr**: PPR × 4 for quadrature decoding.

## Hardware notes / troubleshooting

- **ESP32 pinout:** TMC2209 STEP = GPIO18, DIR = GPIO19, EN = GPIO23 (LOW = on). AS5600 SDA = GPIO22, SCL = GPIO21
  (I2C address 0x36, 4096 counts/rev).
- **Motor doesn't move or hum, but the ESP32 prints fine (TMC2209):** the EN pin was not making good contact.
  The TMC2209 stays disabled unless EN is held LOW, so a loose EN wire looks exactly like a dead driver.
  Quick check: with power on, try to turn the shaft by hand. If it turns freely, the driver is off (check EN, VIO 3.3 V, VM).
  If it's stiff, the driver is on (check STEP/DIR pins and the Vref current setting).
- **Startup homing (working):** `firmware/homing_stallguard` uses TMC2209 StallGuard over UART (driver RX pin -> GPIO16,
  and -> 1k -> GPIO17; libraries TMCStepper + FastAccelStepper). The arm runs into both faces of the single nub, and the
  point opposite the nub becomes 0 (left negative, right positive), with soft limits 10 deg inside the nub. Free-running
  SG_RESULT at 141 deg/s is ~88-102; stalled is 0-84 with frequent dips below 35. Tuned on the rig: stall = reading <= 30 or 4-sample avg < 50
  (SG_HARD / SG_AVG; the first guess of 40 / 80 false-triggered before the nub). Use these going forward.
  Measured: range between the nub faces 309-315 deg -> working range about +/-144 deg (config.py arm_limit).
  Step count verified: 90 deg commanded = a quarter turn (1/16 microstepping set over UART).
  (The earlier pendulum-bump homing in `firmware/homing` false-triggered from arm motion and is superseded.)
- **Sign conventions (firmware = simulation):** arm angle theta positive = counterclockwise seen from above (the 'r' key,
  DIR HIGH). Pendulum alpha: 0 = upright, +/-180 = hanging, positive = tipping to your LEFT when standing outside looking
  along the arm at the motor. The AS5600 counts the other way, so the firmware uses ALPHA_SIGN = -1.
- **Balance only:** `firmware/balance` = homing + pendulum zeroing + LQR with the model-based observer at 100 Hz
  (gains for the measured pendulum, smooth setting R = 1e-3 / observer noise 20). Press b, lift the pendulum slowly;
  it takes over within 5 deg (accel capped at 50 rad/s^2; 20 deg / 150 flung the arm on the rig).
  Press c first for a no-motion sign check. Stops past 35 deg, near the arm limit, or on any key. FastAccelStepper forward planning
  is set to 4 ms: the loop tolerates ~8 ms of motor delay but falls with ~20 ms (simulated).
- **MILESTONE (2026-12-16): the physics method balances the real pendulum.** `firmware/balance` with catch zone 5 deg,
  accel cap 50 rad/s^2, LQR R = 1e-3 / observer noise 20 held it upright hands-free and recovered from finger taps
  (video IMG_1031). Next: energy swing-up on the rig.
- **Smoothing the balance (hunting):** the arm hunting between two spots is stick-slip friction in the pendulum
  bearing (sim: no friction -> 0.4 deg arm swing, config friction -> ~7 deg). Gain changes only help ~40 %
  (extra arm-speed damping, LQR Q_thd 0.5 -> 2, now the default gain set). Friction compensation doesn't help (it sticks
  at zero speed). DITHER does: a 50 Hz +/-40 rad/s^2 jiggle (~0.03 deg) keeps the bearing sliding -> sim hunting
  7 -> 0.3 deg. Needs ~2x more dither per 2x friction; tune live with + / - while balancing, g switches gain sets.
- **Swing-up v2, choreographed (u key in firmware/balance):** v1 (bang-bang energy pumping) looked erratic. v2 =
  (1) fixed opening move +25/-25/+25 rad/s^2 over 0.48 s, (2) smooth pumping u = 2*(E_t-E)/E0*30*alpha_dot*cos(alpha)/5
  (sat 30) - 8*theta - 2*theta_dot with E_t = +8 %, (3) catch inside 30 deg with strong gains for 1 s, then user K_LQR.
  One attempt: if not caught in 4 s or it falls, arm stops, returns to centre, waits for the pendulum to hang still,
  pauses 2 s, retries (max 5). Sim: 10/11 variants caught, always at 1.56-1.96 s, arm ~34 deg (max 53). A purely
  open-loop trajectory (optimised) was tried and rejected: either whipped over the top or missed with small model errors.
  Biggest remaining sensitivity: pendulum swing period (-6 % missed) -> measure pend_period.
  On the rig v2 at pump 30 / opening 25 fell short -> defaults raised to 40 / 40 (sim: copes with up to ~8x the
  config bearing losses, arm ~45-52 deg). [ / ] change both by 5 (10..50) live; each miss prints how close it got.
- Test sketches: `firmware/stepper_lr` (l / r = 10 deg left / right) and `firmware/stepper_test`
  (smooth moves plus the `ramp` / `speed` tests that measure max_accel / max_speed for config.py).

## Conventions

`theta` is the arm angle and `alpha` is the pendulum angle (**0 = upright**, ±π = hanging). The control
input `u` is the arm **angular acceleration** (rad/s²), which matches how a stepper is driven: the
ESP32 integrates `u` into a step rate. The sim reports the peak torque the motor needed, so you can
compare it with your stepper's torque at speed.

## Simulation results: YOUR RIG (measured config.py, 20 seeds per scenario)

Measured pendulum: 8 g rod, 77.5 mm long, with an 11.5 g end mass at 60 mm. Total 19.5 g, centre of mass 51 mm from the pivot,
predicted swing period 0.49 s. Stepper, encoder and friction values are still the defaults.

| Scenario | Method | Success | Time until stays upright (s, median) | RMS pendulum angle (deg) | RMS arm angle (deg) | Max arm travel (deg) | Mean |accel| (rad/s²) | Peak motor torque (N·m) |
|---|---|---|---|---|---|---|---|---|
| nominal | Physics (energy + LQR) | 100% | 0.87 | 0.16 | 0.6 | 77 | 20.5 | 0.066 |
| nominal | RL (SAC) | 100% | 0.59 | 0.17 | 11.0 | 101 | 42.1 | 0.087 |
| mismatch | Physics (energy + LQR) | 90% | 1.13 | 0.32 | 1.4 | 80 | 20.9 | 0.081 |
| mismatch | RL (SAC) | 100% | 0.57 | 0.21 | 11.4 | 102 | 44.4 | 0.110 |
| kicks | Physics (energy + LQR) | 100% | 0.87 | 0.14 | 0.5 | 77 | 20.7 | 0.066 |
| kicks | RL (SAC) | 100% | 0.59 | 0.19 | 11.3 | 101 | 42.0 | 0.087 |
| balance | Physics (energy + LQR) | 100% | 0.00 | 0.15 | 0.6 | 9 | 18.8 | 0.023 |
| balance | RL (SAC) | 100% | 0.00 | 0.17 | 11.2 | 13 | 40.5 | 0.030 |

- **Both methods work on your pendulum.** They swing it up and balance it in every nominal, push and near-upright run.
- **Physics method:** retuned for the shorter, faster pendulum (R = 3e-4, observer noise 60, swing accel 30 % of max).
  It keeps the arm centred (about 0.6° RMS) and uses about half the motor effort of RL. With measurements off by up to ±25 % it succeeds 90 % of the time.
  The failures happen during swing-up.
- **RL (SAC, retrained on these parameters, about 150k steps):** swings up faster (0.6 s vs 0.9 s) and succeeded in all 20 runs
  with wrong measurements. It holds the pendulum about as precisely (0.17° vs 0.16°), but parks the arm about 11° off centre
  and uses about twice the acceleration.
- Your pendulum is short, so it falls about twice as fast as the placeholder one (unstable pole 12.7 rad/s vs 7.4 rad/s).
  100 Hz control is still enough, but don't go lower.

## Earlier results (original placeholder parameters, rod only, no end mass; 20 seeds per scenario)

| Scenario | Method | Success | Time until stays upright (s, median) | RMS pendulum angle (deg) | RMS arm angle (deg) | Max arm travel (deg) | Mean |accel| (rad/s²) | Peak motor torque (N·m) |
|---|---|---|---|---|---|---|---|---|
| nominal | Physics (energy + LQR) | 100% | 2.38 | 0.06 | 0.6 | 62 | 13.6 | 0.094 |
| nominal | RL (SAC) | 100% | 1.16 | 0.23 | 8.9 | 72 | 62.9 | 0.120 |
| mismatch | Physics (energy + LQR) | 80% | 2.34 | 0.16 | 0.8 | 57 | 12.5 | 0.132 |
| mismatch | RL (SAC) | 85% | 1.17 | 0.24 | 8.9 | 74 | 63.3 | 0.208 |
| kicks | Physics (energy + LQR) | 100% | 7.27 | 0.07 | 0.6 | 63 | 16.0 | 0.094 |
| kicks | RL (SAC) | 100% | 5.65 | 1.17 | 12.0 | 99 | 55.1 | 0.122 |
| balance | Physics (energy + LQR) | 100% | 0.00 | 0.07 | 0.5 | 14 | 9.6 | 0.037 |
| balance | RL (SAC) | 100% | 0.00 | 0.22 | 9.0 | 19 | 61.3 | 0.046 |

Scenarios: **nominal** is a swing-up from hanging. In **mismatch**, the sim's physical parameters are off by up to ±25 %,
and the physics controller still uses the nominal model, which tests what happens if your measurements are wrong.
**kicks** adds hard pushes of ±3 rad/s at 5 s and 7 s. **balance** starts within ±8° of upright.

What the results show:
- **Both methods swing up and balance reliably.** The derived equations match PyBullet to within about 1.5° over 4 s of forced motion,
  and the free-swing period matches to 0.03 %.
- **The physics method is far more precise and gentler on the motor.** RMS pendulum error is about 0.06°, versus about 0.23° for RL, and the arm stays
  centred (under 1° RMS vs about 9°). It uses about 5× less average acceleration. Most of this comes from the
  model-based observer: before it was added, LQR on finite-differenced encoder counts gave about 1.5° RMS.
- **RL swings up about 2× faster** (about 1.2 s vs 2.4 s), because it learned an aggressive bang-bang swing that uses the full
  acceleration limit. It is slightly more tolerant of wrong parameters (85 % vs 80 %) because it was trained with randomised
  parameters. The cost is high-frequency ±150 rad/s² chatter, which can make a real stepper skip steps.
- In the kicks scenario, the LQR absorbed the 3 rad/s pushes without falling. RL was knocked over once and swung back up.
- The physics method's failures under mismatch happen in swing-up: the energy target depends on the measured inertia, so
  **measuring `pend_period` accurately matters**.

**After adding the end mass** (placeholders: 15 g rod 200 mm, 25 g end mass at 190 mm), the physics controller
re-derives its model and LQR from `config.py` with no other changes: 100 % nominal, 85 % mismatch, 100 % kicks.
The trained RL policy got 0 % at swinging it up: it learned the old pendulum and must be retrained on the new parameters
(see results_tipmass/; retrained policy for your rig: models/rl_policy.zip, results in results_real/). RL is tied to the hardware it was trained on, while the physics method only needs the new numbers.

RL training notes: the first reward function let SAC learn to spin the pendulum continuously instead of balancing it.
The reward now penalises fast passes through the top and gives a bonus for slow upright balance. A second
fine-tuning stage with a stronger arm-centring weight stops the policy from parking the arm 50–100° off centre.
