"""
METHOD 1 - physics-driven control.

  * Swing-up: energy pumping (Astrom & Furuta). Pendulum energy, zero when upright & still:
        E = 1/2 J_p alpha_d^2 + m g l (cos(alpha) - 1)
    From the EOM, dE/dt = m r l cos(alpha) alpha_d * u  (+ friction), so choosing
        u = k * (E_target - E) * sign(alpha_d cos(alpha))
    adds energy until E -> E_target (a small surplus, so it still reaches the top if the
    measured parameters are a bit off).
    A weak PD term keeps the arm near its centre during pumping.
  * Balance: discrete-time LQR on the linearised EOM  x = [theta, alpha, theta_d, alpha_d].
  * State estimation: a model-based observer (steady-state Kalman filter) predicts the pendulum
    with the nonlinear EOM and corrects with the encoder. Gives a much cleaner alpha_d than
    differentiating encoder counts. Arm angle/speed come straight from the stepper commands.
  * Hand-off: LQR when |alpha| < catch_angle, back to swing-up if |alpha| > drop_angle.

Everything here is a few multiplies per loop - runs on an ESP32 trivially (see `c_header()`).
"""
import math
import numpy as np

from config import PendulumParams
from dynamics import FurutaModel, dlqr
from scipy.linalg import solve_discrete_are


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class PhysicsController:
    def __init__(self, p: PendulumParams,
                 Q=(5.0, 50.0, 0.5, 1.0), R=3e-4,
                 swing_gain=6.0, swing_accel_frac=0.30, center_kp=15.0, center_kd=2.0,
                 catch_angle=math.radians(20), drop_angle=math.radians(35), energy_margin=0.15, obs_accel_noise=60.0):
        self.p = p
        self.model = FurutaModel(p)
        Ad, Bd = self.model.discrete(p.dt)
        self.K = dlqr(Ad, Bd, np.diag(Q), np.array([[R]]))   # u = -K x
        self.sgn = self.model.coupling_sign()
        self.E0 = 2 * p.pend_mass * p.g * p.l                  # energy deficit when hanging still
        self.swing_gain, self.swing_amax = swing_gain, swing_accel_frac * p.max_accel
        self.center_kp, self.center_kd = center_kp, center_kd
        self.catch, self.drop = catch_angle, drop_angle
        self.E_target = energy_margin * self.E0   # aim slightly ABOVE the top: robust to mis-measured params
        # ---- observer gains: steady-state Kalman for [alpha, alpha_d] with model-predicted accel
        dt = p.dt
        F = np.array([[1, dt], [0, 1]]); G = np.array([[dt ** 2 / 2], [dt]])
        Qn = G @ G.T * obs_accel_noise ** 2                 # unmodelled accel (model error, friction)
        Rn = np.array([[p.encoder_resolution ** 2 / 12]])  # quantisation noise
        H = np.array([[1.0, 0.0]])
        P = solve_discrete_are(F.T, H.T, Qn, Rn)
        self.L = (P @ H.T @ np.linalg.inv(H @ P @ H.T + Rn)).ravel()
        self.reset()

    def reset(self):
        self.mode = "swing"
        self.xhat = None
        self.u_prev = 0.0

    def estimate(self, x):
        """Observer step. x is the measured state [theta, alpha(quantised), theta_d, alpha_d(ignored)]."""
        th, al_m, thd, _ = x
        if self.xhat is None:
            self.xhat = np.array([al_m, 0.0])
        else:
            dt, n = self.p.dt, 4
            a, ad = self.xhat
            thd0 = thd - self.u_prev * dt
            for i in range(n):                                 # predict with nonlinear EOM
                add = self.model.alpha_dd(a, ad, thd0 + self.u_prev * dt * i / n, self.u_prev)
                a, ad = a + ad * dt / n + 0.5 * add * (dt / n) ** 2, ad + add * dt / n
            e = wrap(al_m - a)                                 # correct with encoder
            self.xhat = np.array([wrap(a + self.L[0] * e), ad + self.L[1] * e])
        return th, self.xhat[0], thd, self.xhat[1]

    def energy(self, alpha, alpha_d):
        p = self.p
        return 0.5 * p.J_pivot * alpha_d ** 2 + p.pend_mass * p.g * p.l * (math.cos(alpha) - 1)

    def __call__(self, x):
        th, al, thd, ald = self.estimate(x)
        al = wrap(al)
        if self.mode == "swing" and abs(al) < self.catch:
            self.mode = "balance"
        elif self.mode == "balance" and abs(al) > self.drop:
            self.mode = "swing"

        if self.mode == "balance":
            u = float(-(self.K @ np.array([th, al, thd, ald]))[0])
        else:
            E = self.energy(al, ald)
            s = ald * math.cos(al) * self.sgn
            if abs(s) < 1e-3:              # at rest at the bottom: give it a nudge
                s = 1.0
            pump = self.swing_gain * ((self.E_target - E) / self.E0) * self.swing_amax * math.copysign(1.0, s)
            pump = float(np.clip(pump, -self.swing_amax, self.swing_amax))
            u = pump - self.center_kp * th - self.center_kd * thd
        u = float(np.clip(u, -self.p.max_accel, self.p.max_accel))
        self.u_prev = u
        return u

    def c_header(self) -> str:
        """Gains to paste into the ESP32 firmware."""
        k = ", ".join(f"{v:.6f}f" for v in self.K.ravel())
        p = self.p
        return (f"// generated by physics_controller.py\n"
                f"const float K_LQR[4] = {{{k}}};  // u = -(K . [theta, alpha, theta_d, alpha_d])\n"
                f"const float J_PIVOT = {p.J_pivot:.6e}f, M_G_L = {p.pend_mass*p.g*p.l:.6e}f;\n"
                f"const float SWING_GAIN = {self.swing_gain}f, SWING_AMAX = {self.swing_amax:.2f}f;\n"
                f"const float CENTER_KP = {self.center_kp}f, CENTER_KD = {self.center_kd}f;\n"
                f"const float CATCH_RAD = {self.catch:.4f}f, DROP_RAD = {self.drop:.4f}f;\n"
                f"const float OBS_L[2] = {{{self.L[0]:.6f}f, {self.L[1]:.6f}f}};  // observer gains\n"
                f"const float MAX_ACCEL = {p.max_accel:.1f}f, CONTROL_HZ = {p.control_hz:.0f}f;\n")


if __name__ == "__main__":
    c = PhysicsController(PendulumParams())
    print("LQR K =", c.K)
    Ad, Bd = c.model.discrete()
    print("closed-loop |eig| =", np.abs(np.linalg.eigvals(Ad - Bd @ c.K)))
    print(c.c_header())
