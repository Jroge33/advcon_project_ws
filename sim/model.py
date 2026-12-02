"""Reduced-order forward and pitch dynamics for the torque-input robot.

The state is (x, v, phi, q): axle position, forward speed, pitch measured from
the settled pose (positive tips the elevated COM forward), and pitch rate. The
input u is the total wheel torque (left + right). The equations of motion are

    M v_dot   + m b q_dot = u / r + m a q^2 - F_rr(v)
    m b v_dot + I q_dot   = -u + m g (a - d) - k phi - c q

with a(phi) = d cos(phi) + h sin(phi) and b(phi) = h cos(phi) - d sin(phi), the
COM offsets ahead of and above the axle in the level frame. The k, c terms
model the front caster as a soft pitch support about the settled pose. See the
README "Model and stability analysis" section for the derivation.
"""

from dataclasses import dataclass
import math


# N. Identified from the torque PI needed to hold constant speed in the
# nominal Gazebo run: 2 * 0.016506 N m / 0.03575 m.
GAZEBO_ROLLING_RESISTANCE = 0.923


@dataclass(frozen=True)
class Plant:
    """Nominal forward-pitch model with a soft caster support (k, c).

    Field names map to the README symbols: forward_mass M, chassis_mass m,
    com_height h, com_forward d, pitch_inertia I, wheel_radius r,
    pitch_stiffness k, pitch_damping c.
    """

    # CAD-based mass properties for the straight-line approximation.
    forward_mass: float = 5.688  # kg, including reflected wheel inertia
    chassis_mass: float = 4.978  # kg
    com_height: float = 0.3252  # m above the wheel axle
    pitch_inertia: float = 1.716  # kg m^2, about the axle
    wheel_radius: float = 0.03575  # m
    pitch_stiffness: float = 40.0  # N m/rad, assumed about the resting pose
    pitch_damping: float = 9.0  # N m s/rad, assumed
    wheel_torque_limit: float = 0.30  # N m per wheel
    com_forward: float = 0.02554  # m ahead of the axle at the settled pitch
    rolling_resistance: float = 0.0  # N, effective longitudinal force at cruising speed

    def __post_init__(self):
        # The mass matrix [[M, m b], [m b, I]] stays invertible for every pitch
        # when M I > (m sqrt(h^2 + d^2))^2, because |b(phi)| <= sqrt(h^2 + d^2).
        largest_coupling = self.chassis_mass * math.hypot(self.com_height, self.com_forward)
        if (self.forward_mass <= 0 or self.pitch_inertia <= 0 or self.wheel_radius <= 0
                or self.forward_mass * self.pitch_inertia <= largest_coupling**2):
            raise ValueError("Invalid plant geometry or nonpositive forward-pitch mass matrix")

    def acceleration_terms(self, pitch, pitch_rate, *, speed=0.0):
        """Return (f_v, g_v, f_q, g_q) so v_dot = f_v + g_v u and q_dot = f_q + g_q u.

        u is the total wheel torque. Both accelerations are affine in u, which is
        what lets the SMC law solve for the torque directly.
        """
        mh = self.chassis_mass * self.com_height
        md = self.chassis_mass * self.com_forward
        sine, cosine = math.sin(pitch), math.cos(pitch)
        # The rotated COM height sets the off-diagonal mass-matrix term.
        coupling = mh * cosine - md * sine  # m b(phi)
        # Right-hand side without u: centripetal pull m a q^2 and rolling resistance.
        forward_force = (mh * sine + md * cosine) * pitch_rate**2 + self._longitudinal_force(speed)
        # Gravity moment relative to the settled pose: m g (a(phi) - d).
        pitch_moment = self._pitch_moment(
            pitch, pitch_rate, 9.81 * (mh * sine + md * (cosine - 1))
        )
        determinant = self.forward_mass * self.pitch_inertia - coupling**2
        # Invert the two-by-two mass matrix with torque entering as [u/r, -u]:
        # [v_dot, q_dot] = (1/det) [[I, -m b], [-m b, M]] [forward, pitch].
        return (
            (self.pitch_inertia * forward_force - coupling * pitch_moment) / determinant,
            (self.pitch_inertia / self.wheel_radius + coupling) / determinant,
            (self.forward_mass * pitch_moment - coupling * forward_force) / determinant,
            -(self.forward_mass + coupling / self.wheel_radius) / determinant,
        )

    def _pitch_moment(self, pitch, pitch_rate, gravity_from_trim):
        """Total pitch moment, excluding the -u wheel reaction."""
        # The static support preload cancels the gravitational moment at trim.
        return gravity_from_trim - self.pitch_stiffness * pitch - self.pitch_damping * pitch_rate

    def _longitudinal_force(self, speed):
        """Smooth Coulomb rolling resistance (Olsson et al., 1998)."""
        # Regularize the sign near rest so the resistive force vanishes at zero speed.
        return -self.rolling_resistance * math.tanh(speed / 0.01)


class LiftedCasterPlant(Plant):
    """Forward-pitch dynamics with no moment from caster support.

    Used by the optional --smc-caster-aware Gazebo mode while the measured
    caster clearance shows the caster is off the floor.
    """

    def _pitch_moment(self, pitch, pitch_rate, gravity_from_trim):
        # With the caster unloaded, restore the gravity moment that the trim preload canceled.
        return gravity_from_trim + 9.81 * self.chassis_mass * self.com_forward

