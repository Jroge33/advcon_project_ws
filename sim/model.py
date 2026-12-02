"""Reduced-order forward and pitch dynamics for the torque-input robot."""

from dataclasses import dataclass
import math


GAZEBO_ROLLING_RESISTANCE = 0.923  # N, identified from the nominal steady hold


@dataclass(frozen=True)
class Plant:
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
        largest_coupling = self.chassis_mass * math.hypot(self.com_height, self.com_forward)
        if (self.forward_mass <= 0 or self.pitch_inertia <= 0 or self.wheel_radius <= 0
                or self.forward_mass * self.pitch_inertia <= largest_coupling**2):
            raise ValueError("Invalid plant geometry or nonpositive forward-pitch mass matrix")

    def acceleration_terms(self, pitch, pitch_rate, *, speed=0.0):
        """Return drift and total-wheel-torque gains for v_dot and q_dot."""
        mh = self.chassis_mass * self.com_height
        md = self.chassis_mass * self.com_forward
        sine, cosine = math.sin(pitch), math.cos(pitch)
        # The rotated COM height sets the off-diagonal mass-matrix term.
        coupling = mh * cosine - md * sine
        forward_force = (mh * sine + md * cosine) * pitch_rate**2 + self._longitudinal_force(speed)
        pitch_moment = self._pitch_moment(
            pitch, pitch_rate, 9.81 * (mh * sine + md * (cosine - 1))
        )
        determinant = self.forward_mass * self.pitch_inertia - coupling**2
        # Invert the two-by-two mass matrix with torque entering as [u/r, -u].
        return (
            (self.pitch_inertia * forward_force - coupling * pitch_moment) / determinant,
            (self.pitch_inertia / self.wheel_radius + coupling) / determinant,
            (self.forward_mass * pitch_moment - coupling * forward_force) / determinant,
            -(self.forward_mass + coupling / self.wheel_radius) / determinant,
        )

    def _pitch_moment(self, pitch, pitch_rate, gravity_from_trim):
        # The static support preload cancels the gravitational moment at trim.
        return gravity_from_trim - self.pitch_stiffness * pitch - self.pitch_damping * pitch_rate

    def _longitudinal_force(self, speed):
        # Regularize the sign near rest so the resistive force vanishes at zero speed.
        return -self.rolling_resistance * math.tanh(speed / 0.01)


class LiftedCasterPlant(Plant):
    """Forward-pitch dynamics with no moment from caster support."""

    def _pitch_moment(self, pitch, pitch_rate, gravity_from_trim):
        # With the caster unloaded, restore the gravity moment that the trim preload canceled.
        return gravity_from_trim + 9.81 * self.chassis_mass * self.com_forward


@dataclass(frozen=True)
class CompliantCasterPlant(Plant):
    """Fixed-axle-height model with a unilateral front caster contact."""

    caster_forward: float = 0.125  # m ahead of the axle at trim
    caster_below_axle: float = 0.0263  # m below the axle at trim
    caster_stiffness: float = 1e7  # N/m, effective model parameter
    caster_dissipation: float = 50.0  # s/m, effective model parameter
    rolling_resistance: float = GAZEBO_ROLLING_RESISTANCE

    @property
    def caster_preload(self):
        """Static normal force that balances gravity at the settled pose."""
        return 9.81 * self.chassis_mass * self.com_forward / self.caster_forward

    @property
    def contact_step(self):
        """Resolve the shortest elastic period implied by the model geometry."""
        coupling = self.chassis_mass * math.hypot(self.com_height, self.com_forward)
        effective_inertia = self.pitch_inertia - coupling**2 / self.forward_mass
        arm = math.hypot(self.caster_forward, self.caster_below_axle)
        return 0.1 * math.sqrt(effective_inertia / self.caster_stiffness) / arm

    def caster_contact(self, pitch, pitch_rate):
        """Return signed clearance, upward force, and horizontal moment arm."""
        sine, cosine = math.sin(pitch), math.cos(pitch)
        arm = self.caster_forward * cosine - self.caster_below_axle * sine
        # The effective compression at rest supplies the static preload.
        clearance = (self.caster_below_axle * (1 - cosine) - self.caster_forward * sine
                     - self.caster_preload / self.caster_stiffness)
        compression_rate = arm * pitch_rate
        # Clamp both factors so the caster can push on the chassis without pulling it down.
        force = (self.caster_stiffness * max(-clearance, 0.0)
                 * max(1 + self.caster_dissipation * compression_rate, 0.0))
        return clearance, force, arm

    def _pitch_moment(self, pitch, pitch_rate, gravity_from_trim):
        _, force, arm = self.caster_contact(pitch, pitch_rate)
        return gravity_from_trim + 9.81 * self.chassis_mass * self.com_forward - arm * force
