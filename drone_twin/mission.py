"""Track a two-leg mission with the six-degree-of-freedom quadrotor model."""

from math import atan2, cos, pi, sin, sqrt

import numpy as np

from .quadrotor import FlightState, SPIN_SIGNS, euler_rates

PHASES = (
    (3, (0, 0, 1), 0),
    (2, (0, 0, 1), 0),
    (5, (5, 0, 1), 0),
    (2, (5, 0, 1), 0),
    (2, (5, 0, 1), pi / 2),
    (5, (5, 5, 1), pi / 2),
    (2, (5, 5, 1), pi / 2),
)
DESCENT_START_S = sum(duration for duration, _, _ in PHASES)


def mission_reference(dt):
    """Generate position, velocity, acceleration, yaw, and yaw-rate commands."""
    position = np.zeros(3)
    yaw = 0
    for duration, destination, heading in PHASES:
        displacement = np.asarray(destination) - position
        for index in range(round(duration / dt)):
            u = index * dt / duration
            progress = u**3 * (10 + u * (-15 + 6 * u))
            rate = 30 * u**2 * (1 - u)**2 / duration
            acceleration = 60 * u * (1 - u) * (1 - 2 * u) / duration**2
            yield (position + progress * displacement, rate * displacement,
                   acceleration * displacement, yaw + progress * (heading - yaw),
                   rate * (heading - yaw))
        position = np.asarray(destination)
        yaw = heading

    # Ramp into descent and leave margin below the 1 cm/s limit for tracking error.
    descent_rate = 0.0095
    ramp_time = 2
    for index in range(round(110 / dt)):
        elapsed = index * dt
        ramp = min(elapsed / ramp_time, 1)
        distance = descent_rate * (elapsed - ramp_time * ramp * (1 - ramp / 2))
        yield (position - (0, 0, distance), (0, 0, -descent_rate * ramp),
               (0, 0, -descent_rate / ramp_time if ramp < 1 else 0), yaw, 0)


def motor_duties(model, flight, voltage, reference):
    position, velocity, acceleration, yaw, yaw_rate = reference
    desired_acceleration = (acceleration + 2 * (position - flight.position_m)
                            + 3 * (np.asarray(velocity) - flight.velocity_m_s))
    ax, ay, az = desired_acceleration
    vertical = max(1.0, model.frame.gravity_m_s2 + az)
    forward = cos(yaw) * ax + sin(yaw) * ay
    lateral = sin(yaw) * ax - cos(yaw) * ay
    roll, pitch, heading = flight.euler_rad
    errors = (atan2(lateral, sqrt(vertical**2 + forward**2)) - roll,
              atan2(forward, vertical) - pitch,
              atan2(sin(yaw - heading), cos(yaw - heading)))
    dl, dm, dn = (
        inertia * (45 * error + 12 * (target - rate))
        for inertia, error, target, rate in zip(
            model.frame.inertia_kg_m2, errors, (0, 0, yaw_rate),
            euler_rates(flight.euler_rad, flight.body_rates_rad_s))
    )
    thrust = model.frame.mass_kg * sqrt(ax**2 + ay**2 + vertical**2)
    kt, kq = model.propeller.loads(1, (0, 0, 0))
    lever_squared = model.frame.arm_m**2 / 2
    duties = []
    for (hx, hy, _), sign, inflow, rotor_speed in zip(
            model.frame.hubs, SPIN_SIGNS, model.hub_velocities(flight), flight.rotor_speeds_rad_s):
        # Estimate local thrust per speed squared using the current hub inflow.
        load_speed = max(rotor_speed, model.hover_speed())
        local_thrust, _ = model.propeller.loads(load_speed, inflow)
        local_kt = max(kt / 4, local_thrust / load_speed**2)
        rotor_thrust = (thrust + (dl * hy - dm * hx) / lever_squared) / 4
        speed = sqrt(max(0, rotor_thrust / local_kt - dn * sign / (4 * kq)))
        _, torque = model.propeller.loads(speed, inflow)
        motor_voltage = (model.motor.back_emf_v_s_rad * speed
                         + model.motor.resistance_ohm * torque / model.motor.torque_constant_nm_a)
        # Limit voltage above the current back EMF during ground spin-up.
        if flight.position_m[2] == 0:
            motor_voltage = min(motor_voltage, model.motor.back_emf_v_s_rad * rotor_speed + 1.2)
        duties.append(min(1, motor_voltage / voltage))
    return duties


def simulate_mission(model, dt=0.02):
    """Return flight and command histories, ending at touchdown or battery cutoff."""
    flight = FlightState()
    battery = model.battery.initial_state()
    actual, commanded = [], []
    airborne = False
    for index, reference in enumerate(mission_reference(dt)):
        time = index * dt
        position, velocity, _, yaw, _ = reference
        actual.append((time, *flight.position_m, np.linalg.norm(flight.velocity_m_s[:2]),
                       np.degrees(flight.euler_rad[2]), flight.velocity_m_s[2], battery.voltage_v,
                       *np.degrees(flight.euler_rad[:2])))
        commanded.append((time, *position, np.linalg.norm(velocity[:2]), np.degrees(yaw), velocity[2]))
        altitude = flight.position_m[2]
        if battery.disarmed:
            raise RuntimeError(f"Battery cutoff at {time:.2f} s during the mission.")
        if airborne and altitude == 0:
            return np.array(actual), np.array(commanded)
        airborne |= altitude > 0
        duties = motor_duties(model, flight, battery.voltage_v, reference)
        result = model.step(flight, battery, duties, dt)
        flight, battery = result.flight, result.battery
    raise RuntimeError("The simulated quadrotor did not reach touchdown.")
