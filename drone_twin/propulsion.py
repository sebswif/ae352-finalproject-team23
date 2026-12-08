"""Blade-element momentum, motor, and battery models from draft Sections 3.2 and 3.5."""

from dataclasses import dataclass
from math import atan, hypot, pi, sqrt


def bisect_zero(function, lower, upper, iterations=35):
    """Find the zero of an increasing function on a sign-changing bracket."""
    for _ in range(iterations):
        middle = (lower + upper) / 2
        if function(middle) > 0:
            upper = middle
        else:
            lower = middle
    return (lower + upper) / 2


@dataclass(frozen=True)
class Propeller:
    radius_m: float
    pitch_to_diameter: float
    blade_chord_m: float
    blades: int = 2
    air_density_kg_m3: float = 1.225
    lift_slope_per_rad: float = 5.7
    induced_power_factor: float = 1.15
    profile_drag_coefficient: float = 0.02
    speed_of_sound_m_s: float = 343.0
    tip_speed_floor_m_s: float = 1.0
    pitch_75_override_rad: float | None = None
    max_speed_override_rad_s: float | None = None
    profile_drag_coefficient: float = 0.0
    max_thrust_n: float = float("inf")

    @property
    def solidity(self):
        return self.blades * self.blade_chord_m / (pi * self.radius_m)

    @property
    def pitch_75_rad(self):
        if self.pitch_75_override_rad is not None:
            return self.pitch_75_override_rad
        return atan(0.42 * self.pitch_to_diameter)

    @property
    def max_speed_rad_s(self):
        if self.max_speed_override_rad_s is not None:
            return self.max_speed_override_rad_s
        return 0.6 * self.speed_of_sound_m_s / self.radius_m

    def coefficients(self, speed_rad_s, hub_velocity):
        """Return (C_T, C_P) on the positive-thrust branch of the draft's BEMT equations."""
        tip = max(speed_rad_s * self.radius_m, self.tip_speed_floor_m_s)
        mu = hypot(*hub_velocity) / tip
        climb = hub_velocity[2] / tip
        slope = self.solidity * self.lift_slope_per_rad / 4
        unloaded_ct = slope * (2 * self.pitch_75_rad / 3 * (1 + 1.5 * mu**2) - climb)
        induced = 0.0
        ct = 0.0
        if unloaded_ct > 0:
            if mu == 0:
                # Hover: 2 lambda_ind^2 + slope lambda_ind = unloaded_ct.
                induced = 2 * unloaded_ct / (slope + sqrt(slope**2 + 8 * unloaded_ct))
            else:
                def residual(inflow):
                    return 2 * inflow * hypot(mu, inflow) + slope * inflow - unloaded_ct

                induced = bisect_zero(residual, 0, sqrt(unloaded_ct / 2))
            ct = 2 * induced * hypot(mu, induced)
<<<<<<< HEAD
        profile_power = self.solidity * self.profile_drag_coefficient * (1 + 3 * mu**2) / 8
        cp = (self.induced_power_factor * induced + climb) * ct + profile_power
=======
        cp = (self.induced_power_factor * induced + climb) * ct
        cp += self.solidity * self.profile_drag_coefficient / 8 * (1 + 4.65 * mu**2)
>>>>>>> 3e04f5e717d0640e47557ae30a961c1314f9c6ab
        return ct, cp

    def loads(self, speed_rad_s, hub_velocity):
        """Return thrust [N] and resisting shaft torque [N m]."""
        if speed_rad_s <= 0:
            return 0.0, 0.0
        ct, cp = self.coefficients(speed_rad_s, hub_velocity)
        scale = 0.5 * self.air_density_kg_m3 * pi * self.radius_m**2
        scale *= (speed_rad_s * self.radius_m)**2
        return min(scale * ct, self.max_thrust_n), scale * self.radius_m * max(0.0, cp)

    def hover_speed(self, weight_n):
        if weight_n / 4 > self.max_thrust_n:
            raise ValueError("Hover trim requires thrust outside the propeller limits.")
        ct, _ = self.coefficients(0, (0, 0, 0))
        area = pi * self.radius_m**2
        return sqrt(weight_n / (2 * self.air_density_kg_m3 * area * ct)) / self.radius_m


@dataclass(frozen=True)
class Motor:
    resistance_ohm: float
    torque_constant_nm_a: float
    back_emf_v_s_rad: float
    spool_time_s: float
    esc_efficiency: float

    def current(self, motor_voltage, speed_rad_s):
        return max(0.0, (motor_voltage - self.back_emf_v_s_rad * speed_rad_s) / self.resistance_ohm)

    def steady_speed(self, motor_voltage, propeller, hub_velocity):
        if motor_voltage <= 0:
            return 0.0
        upper = min(propeller.max_speed_rad_s, motor_voltage / self.back_emf_v_s_rad)
        if hypot(*hub_velocity) == 0:
            # At zero inflow Q = k_Q Omega^2, so the voltage balance is quadratic.
            _, kq = propeller.loads(1.0, hub_velocity)
            load = kq * self.resistance_ohm / self.torque_constant_nm_a
            emf = self.back_emf_v_s_rad
            return min(upper, 2 * motor_voltage / (emf + sqrt(emf**2 + 4 * load * motor_voltage)))

        def residual(speed):
            _, torque = propeller.loads(speed, hub_velocity)
            return torque - self.torque_constant_nm_a * self.current(motor_voltage, speed)

        if residual(upper) <= 0:
            return upper
        return bisect_zero(residual, 0, upper, iterations=24)


@dataclass(frozen=True)
class BatteryState:
    voltage_v: float
    depth_of_discharge: float = 0.0
    energy_j: float = 0.0
    disarmed: bool = False


@dataclass(frozen=True)
class Battery:
    cells: int
    capacity_ah: float
    resistance_ohm: float
    cell_ocv_coefficients: tuple[float, ...]
    min_cell_voltage_v: float
    discharge_efficiency: float = 0.8

    def open_circuit_voltage(self, depth):
        voltage = 0.0
        for coefficient in reversed(self.cell_ocv_coefficients):
            voltage = voltage * depth + coefficient
        return self.cells * voltage

    def initial_state(self):
        voltage = self.open_circuit_voltage(0)
        return BatteryState(voltage, disarmed=voltage <= self.cells * self.min_cell_voltage_v)

    def step(self, state, current_a, dt):
        depth = min(1.0, state.depth_of_discharge
                    + current_a * dt / (3600 * self.capacity_ah * self.discharge_efficiency))
        voltage = self.open_circuit_voltage(depth) - current_a * self.resistance_ohm
        disarmed = state.disarmed or depth >= 1 or voltage <= self.cells * self.min_cell_voltage_v
        return BatteryState(voltage, depth, state.energy_j + state.voltage_v * current_a * dt, disarmed)
