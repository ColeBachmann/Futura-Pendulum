"""
Physical parameters of the rotary inverted (Furuta) pendulum.

>>> EVERY VALUE MARKED  # MEASURE  IS A PLACEHOLDER. Replace it with your rig's numbers. <<<

Conventions used everywhere in this project
  theta  : arm angle (stepper), rad, about the vertical axis, + = counter-clockwise seen from above
  alpha  : pendulum angle, rad, 0 = straight UP, +/-pi = hanging down
  u      : commanded arm angular ACCELERATION (rad/s^2). A stepper is position/velocity
           driven, so acceleration is the natural input - the motor torque just has to be
           large enough to follow it (sim reports the torque it needed so you can check).
"""
from dataclasses import dataclass, field, replace
import math


@dataclass
class PendulumParams:
    # ---------------- arm (driven by the stepper) ----------------
    arm_length: float = 0.100      # m   MEASURE: motor axis -> centre-line of pendulum swing plane
    arm_mass: float = 0.0455        # kg  MEASURE: arm + pendulum bearing/encoder hub (moving parts)
    arm_inertia: float | None = None  # kg m^2 about motor axis; None -> estimated (slender bar + hub)

    # ---------------- pendulum = rod + mass on the end ----------------
    rod_length: float = 0.0775      # m   MEASURE: pivot -> far end of the rod
    rod_mass: float = 0.008         # kg  MEASURE: rod alone (plus anything spread along it)
    tip_mass: float = 0.0115         # kg  MEASURE: the added end mass
    tip_distance: float = 0.060      # m   MEASURE: pivot -> CENTRE OF MASS of the end mass  ("pendulum length")
    tip_radius: float = 0.0221      # m   MEASURE: radius of the end mass (treated as a solid sphere/cylinder; small effect)
    # Optional overrides - leave None unless you measured them directly:
    pend_com: float | None = None   # m   pivot -> COM of the WHOLE pendulum (knife-edge balance)
    # Best check on inertia: hang it, swing small (<10 deg), time 20 swings, enter ONE swing period (s).
    pend_period: float | None = None  # s   if given, overrides the computed inertia
    pend_inertia_com: float | None = None  # kg m^2 about whole-pendulum COM, swing axis
    pend_damping: float = 2e-5      # N m s/rad viscous friction at pendulum bearing (fit from decay of free swing)
    pend_coulomb: float = 1e-4      # N m dry friction at pendulum bearing

    # ---------------- stepper + driver ----------------
    steps_per_rev: int = 200        # full steps (1.8 deg motor = 200)
    microsteps: int = 16            # driver microstep setting
    max_accel: float = 150.0        # rad/s^2   what the stepper can do without skipping (test it!)
    max_speed: float = 25.0         # rad/s     ~240 rpm
    holding_torque: float = 0.40    # N m       from motor datasheet (NEMA17 ~0.4)
    arm_limit: float = math.radians(144)  # rad  MEASURED: homing working range +/-144 deg (nub faces ~+/-155, 10 deg margin)

    # ---------------- encoder on the pendulum ----------------
    encoder_cpr: int = 4096         # AS5600 magnetic encoder: 12-bit = 4096 counts / rev (0.088 deg)

    # ---------------- control loop ----------------
    control_hz: float = 100.0       # control loop rate (ESP32 can go faster; 100 Hz is plenty here)
    sim_hz: float = 1000.0          # physics rate in PyBullet
    g: float = 9.81

    # ------------- derived -------------
    @property
    def pend_mass(self) -> float:
        return self.rod_mass + self.tip_mass

    @property
    def pend_length(self) -> float:
        """Overall length (for drawing / scaling): whichever reaches further, rod end or end mass."""
        return max(self.rod_length, self.tip_distance + self.tip_radius)

    @property
    def l(self) -> float:
        """Pivot -> centre of mass of rod + end mass."""
        if self.pend_com is not None:
            return self.pend_com
        return (self.rod_mass * self.rod_length / 2 + self.tip_mass * self.tip_distance) / self.pend_mass

    @property
    def J_pivot_computed(self) -> float:
        """Inertia about the pivot from geometry: rod (m L^2/3) + end mass (m d^2 + 2/5 m r^2)."""
        return (self.rod_mass * self.rod_length ** 2 / 3
                + self.tip_mass * (self.tip_distance ** 2 + 0.4 * self.tip_radius ** 2))

    @property
    def J_com(self) -> float:
        """Pendulum inertia about its COM, about the swing axis."""
        m, l = self.pend_mass, self.l
        if self.pend_period is not None:
            # compound pendulum: T = 2 pi sqrt(J_pivot / (m g l))
            J_pivot = m * self.g * l * (self.pend_period / (2 * math.pi)) ** 2
            return max(J_pivot - m * l ** 2, 1e-9)
        if self.pend_inertia_com is not None:
            return self.pend_inertia_com
        return max(self.J_pivot_computed - m * l ** 2, 1e-9)

    @property
    def J_axial(self) -> float:
        """Inertia about the rod's own long axis (tiny; end mass treated as a sphere)."""
        return 0.4 * self.tip_mass * self.tip_radius ** 2 + 1e-9

    @property
    def J_pivot(self) -> float:
        return self.J_com + self.pend_mass * self.l ** 2

    @property
    def J_arm(self) -> float:
        if self.arm_inertia is not None:
            return self.arm_inertia
        return self.arm_mass * self.arm_length ** 2 / 3.0

    @property
    def dt(self) -> float:
        return 1.0 / self.control_hz

    @property
    def stepper_resolution(self) -> float:
        return 2 * math.pi / (self.steps_per_rev * self.microsteps)

    @property
    def encoder_resolution(self) -> float:
        return 2 * math.pi / self.encoder_cpr

    def scaled(self, **factors) -> "PendulumParams":
        """Return a copy with selected fields multiplied, e.g. p.scaled(pend_mass=1.2)."""
        kw = {}
        for k, f in factors.items():
            v = getattr(self, k)
            kw[k] = None if v is None else v * f
        return replace(self, **kw)


DEFAULT = PendulumParams()

if __name__ == "__main__":
    p = DEFAULT
    print(p)
    print(f"total pendulum mass = {p.pend_mass*1000:.1f} g,  COM from pivot l = {p.l*1000:.1f} mm")
    print(f"J_com = {p.J_com:.3e},  J_pivot = {p.J_pivot:.3e} kg m^2")
    print(f"predicted small-swing period = {2*math.pi*math.sqrt(p.J_pivot/(p.pend_mass*p.g*p.l)):.3f} s  (compare with your stopwatch)")
    print(f"natural freq hanging = {math.sqrt(p.pend_mass*p.g*p.l/p.J_pivot)/(2*math.pi):.2f} Hz")
    print(f"stepper res = {math.degrees(p.stepper_resolution):.4f} deg, encoder res = {math.degrees(p.encoder_resolution):.4f} deg")
