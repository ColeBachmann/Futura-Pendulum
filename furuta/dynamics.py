"""
Equations of motion of the Furuta pendulum, derived symbolically (Lagrange) from the geometry,
with the arm treated as KINEMATICALLY driven by the stepper (input u = arm angular acceleration).

Geometry (matches the URDF in sim_env.py):
  arm frame A = Rz(theta);  pendulum pivot at A*(r, 0, 0)
  pendulum frame P = A * Rx(alpha);  COM at P*(0, 0, l)   (alpha = 0 -> upright)

Result (see `derive()` for the symbolic form):
  (J_com + m l^2) alpha_dd = m g l sin(a) + (m l^2 + Iyy - Izz) sin(a)cos(a) th_d^2 + m r l cos(a) u - b alpha_d
"""
from functools import lru_cache
import numpy as np
import sympy as sp
from scipy.linalg import expm, solve_discrete_are

from config import PendulumParams


@lru_cache(maxsize=1)
def derive():
    t = sp.symbols("t")
    r, m, l, g, b, Ixx, Iyy, Izz = sp.symbols("r m l g b I_xx I_yy I_zz", positive=True)
    th = sp.Function("theta")(t)
    al = sp.Function("alpha")(t)

    def Rz(q):
        return sp.Matrix([[sp.cos(q), -sp.sin(q), 0], [sp.sin(q), sp.cos(q), 0], [0, 0, 1]])

    def Rx(q):
        return sp.Matrix([[1, 0, 0], [0, sp.cos(q), -sp.sin(q)], [0, sp.sin(q), sp.cos(q)]])

    p_com = Rz(th) * (sp.Matrix([r, 0, 0]) + Rx(al) * sp.Matrix([0, 0, l]))
    v = p_com.diff(t)
    # angular velocity of pendulum expressed in pendulum frame
    w = Rx(al).T * sp.Matrix([0, 0, th.diff(t)]) + sp.Matrix([al.diff(t), 0, 0])
    I = sp.diag(Ixx, Iyy, Izz)
    T = sp.Rational(1, 2) * m * (v.T * v)[0] + sp.Rational(1, 2) * (w.T * I * w)[0]
    V = m * g * p_com[2]
    L = T - V
    ad, add, thd, thdd = al.diff(t), al.diff(t, 2), th.diff(t), th.diff(t, 2)
    eq = sp.diff(L.diff(ad), t) - L.diff(al) + b * ad
    a, a_d, a_dd, q, q_d, u = sp.symbols("a a_d a_dd q q_d u")
    eq = eq.subs({add: a_dd, thdd: u, ad: a_d, thd: q_d}).subs({al: a, th: q})
    alpha_dd = sp.simplify(sp.solve(sp.Eq(eq, 0), a_dd)[0])
    syms = dict(a=a, a_d=a_d, q_d=q_d, u=u, r=r, m=m, l=l, g=g, b=b, Ixx=Ixx, Iyy=Iyy, Izz=Izz)
    return alpha_dd, syms


class FurutaModel:
    """Numeric model built from PendulumParams. Used by the physics controller and for verification."""

    def __init__(self, p: PendulumParams):
        self.p = p
        expr, s = derive()
        # Swing-axis inertia is J_com. The other axis perpendicular to the rod has the same value
        # (rod + end mass are symmetric about the rod); the axis along the rod is J_axial (tiny).
        subs = {s["r"]: p.arm_length, s["m"]: p.pend_mass, s["l"]: p.l, s["g"]: p.g,
                s["b"]: p.pend_damping, s["Ixx"]: p.J_com, s["Iyy"]: p.J_com, s["Izz"]: p.J_axial}
        self._f = sp.lambdify((s["a"], s["a_d"], s["q_d"], s["u"]), expr.subs(subs), "numpy")

    def alpha_dd(self, alpha, alpha_d, theta_d, u):
        return self._f(alpha, alpha_d, theta_d, u)

    def deriv(self, x, u):
        """x = [theta, alpha, theta_d, alpha_d]"""
        th, al, thd, ald = x
        return np.array([thd, ald, u, self.alpha_dd(al, ald, thd, u)])

    # -------- linearisation about upright --------
    def linear(self):
        p = self.p
        Jp = p.J_pivot
        a_coef = p.pend_mass * p.g * p.l / Jp          # gravity (unstable)
        b_coef = p.pend_mass * p.arm_length * p.l / Jp  # coupling of arm accel
        d_coef = -p.pend_damping / Jp
        A = np.array([[0, 0, 1, 0],
                      [0, 0, 0, 1],
                      [0, 0, 0, 0],
                      [0, a_coef, 0, d_coef]])
        B = np.array([[0], [0], [1], [b_coef]])
        return A, B

    def linear_numeric(self, eps=1e-6):
        """Finite-difference Jacobian of the nonlinear model at upright (used to cross-check `linear`)."""
        x0, A = np.zeros(4), np.zeros((4, 4))
        for i in range(4):
            dx = np.zeros(4); dx[i] = eps
            A[:, i] = (self.deriv(x0 + dx, 0) - self.deriv(x0 - dx, 0)) / (2 * eps)
        B = ((self.deriv(x0, eps) - self.deriv(x0, -eps)) / (2 * eps)).reshape(4, 1)
        return A, B

    def discrete(self, dt=None):
        dt = dt or self.p.dt
        A, B = self.linear()
        n = A.shape[0]
        M = np.zeros((n + 1, n + 1)); M[:n, :n] = A; M[:n, n:] = B
        E = expm(M * dt)
        return E[:n, :n], E[:n, n:]

    def coupling_sign(self):
        """sign of d(alpha_dd)/du near upright -> used by energy swing-up."""
        return np.sign(self.linear()[1][3, 0])


def dlqr(Ad, Bd, Q, R):
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    return K


if __name__ == "__main__":
    expr, _ = derive()
    print("alpha_dd =", expr)
    m = FurutaModel(PendulumParams())
    A, B = m.linear(); An, Bn = m.linear_numeric()
    print("analytic A,B vs numeric max diff:", np.abs(A - An).max(), np.abs(B - Bn).max())
    print("open-loop poles:", np.linalg.eigvals(A))
