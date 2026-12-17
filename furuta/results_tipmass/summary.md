# Physics vs RL - PyBullet comparison

| Scenario | Method | Success | Time until stays upright (s, median) | RMS pendulum angle (deg) | RMS arm angle (deg) | Max arm travel (deg) | Mean |accel| (rad/s²) | Peak motor torque (N·m) |
|---|---|---|---|---|---|---|---|---|
| nominal | Physics (energy + LQR) | 100% | 2.14 | 0.06 | 0.3 | 74 | 13.9 | 0.182 |
| nominal | RL (SAC) | 0% | nan | nan | nan | 81 | 101.2 | 0.406 |
| mismatch | Physics (energy + LQR) | 85% | 2.21 | 0.06 | 0.6 | 82 | 14.7 | 0.226 |
| mismatch | RL (SAC) | 25% | 1.27 | 0.22 | 9.0 | 82 | 99.1 | 0.603 |
| kicks | Physics (energy + LQR) | 100% | 7.31 | 0.06 | 0.3 | 88 | 18.6 | 0.182 |
| kicks | RL (SAC) | 20% | 7.22 | 0.75 | 9.9 | 81 | 100.7 | 0.419 |
| balance | Physics (energy + LQR) | 100% | 0.00 | 0.05 | 0.3 | 16 | 10.3 | 0.042 |
| balance | RL (SAC) | 100% | 0.00 | 0.31 | 8.9 | 18 | 57.3 | 0.046 |
