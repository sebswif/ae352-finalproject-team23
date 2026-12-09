"""Track the 2 m circular flight reference with the quadrotor model."""

from math import atan2, cos, pi, sin, sqrt

import numpy as np

from .quadrotor import FlightState, SPIN_SIGNS, circle_rotor_speeds, circle_trim, euler_rates


def simulate_circle(model):
    """Return time, XYZ, speed, Euler angles, pack voltage, and energy."""
    history, _ = run_circle(model, model.battery.initial_state())
    return history


def run_circle(model, battery):
    """Return the circular-flight history and final battery state."""
    # Initialize the aircraft in the analytical circular trim.
    trim = circle_trim(model.frame)
    base_speeds = circle_rotor_speeds(model, trim)
    flight = FlightState((2, 0, 1), (0, 0.5, 0), (trim.roll_rad, 0, pi / 2),
                         trim.body_rates_rad_s, base_speeds)
    kt, kq = model.propeller.loads(1, (0, 0, 0))
    lever_squared = model.frame.arm_m**2 / 2
    gravity = model.frame.gravity_m_s2
    dt = 0.01
    rows = []
    for index in range(6001):
        time = index * dt
        rows.append((time, *flight.position_m, np.linalg.norm(flight.velocity_m_s),
                     *flight.euler_rad, battery.voltage_v, battery.energy_j))
        if index == 6000:
            break
        # Track the moving position reference and tangent heading.
        phase = trim.yaw_rate_rad_s * time
        yaw = phase + pi / 2
        reference = np.array((2 * cos(phase), 2 * sin(phase), 1))
        velocity = np.array((-0.5 * sin(phase), 0.5 * cos(phase), 0))
        ax, ay, az = (1.6 * (reference - flight.position_m)
                      + 2.4 * (velocity - flight.velocity_m_s))
        roll, pitch, heading = flight.euler_rad
        rates = euler_rates(flight.euler_rad, flight.body_rates_rad_s)
        errors = (
            trim.roll_rad + (sin(yaw) * ax - cos(yaw) * ay) / gravity - roll,
            (cos(yaw) * ax + sin(yaw) * ay) / gravity - pitch,
            atan2(sin(yaw - heading), cos(yaw - heading)),
        )
        # Convert attitude and rate errors to body moments.
        dl, dm, dn = (
            inertia * (36 * error + 10 * (target - rate))
            for inertia, error, target, rate in
            zip(model.frame.inertia_kg_m2, errors, (0, 0, trim.yaw_rate_rad_s), rates)
        )
        # Allocate thrust and moments around the trim rotor speeds.
        duties = []
        for base, (hx, hy, _), sign, inflow in zip(
                base_speeds, model.frame.hubs, SPIN_SIGNS, model.hub_velocities(flight)):
            thrust_delta = (model.frame.mass_kg * az + (dl * hy - dm * hx) / lever_squared) / 4
            speed = sqrt(max(0, base**2 + thrust_delta / kt - dn * sign / (4 * kq)))
            _, torque = model.propeller.loads(speed, inflow)
            voltage = model.motor.voltage_for_load(speed, torque)
            duties.append(min(1, voltage / battery.voltage_v))
        result = model.step(flight, battery, duties, dt)
        flight, battery = result.flight, result.battery
        if battery.disarmed:
            raise RuntimeError("Battery cutoff before the circular-flight run completed.")
    return np.array(rows), battery
