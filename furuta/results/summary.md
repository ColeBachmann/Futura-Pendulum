# Physics vs RL - PyBullet comparison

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
