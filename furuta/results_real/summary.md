# Physics vs RL - PyBullet comparison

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
