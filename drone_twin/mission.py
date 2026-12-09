"""Track a two-leg mission with the six-degree-of-freedom quadrotor model."""

from math import atan2, cos, pi, sin, sqrt

import numpy as np

from .quadrotor import FlightState, SPIN_SIGNS, euler_rates

# Each phase gives its duration, target Earth-frame position, and target yaw.
PHASES = (
    (3, (0, 0, 1), 0),
    (2, (0, 0, 1), 0),
    (5, (5, 0, 1), 0),
    (2, (5, 0, 1), 0),
    (3, (5, 0, 1), pi / 2),
    (2, (5, 0, 1), pi / 2),
    (5, (5, 5, 1), pi / 2),
    (2, (5, 5, 1), pi / 2),
)
DESCENT_START_S = sum(duration for duration, _, _ in PHASES)
LEG_PHASES = (2, 6)


def mission_reference(dt):
    """Generate position and yaw commands and their first two derivatives."""
    position = np.zeros(3)
    yaw = 0
    # Use rest-to-rest minimum-jerk references for takeoff, translation, and yaw.
    for duration, destination, heading in PHASES:
        displacement = np.asarray(destination) - position
        for index in range(round(duration / dt)):
            u = index * dt / duration
            progress = u**3 * (10 + u * (-15 + 6 * u))
            rate = 30 * u**2 * (1 - u)**2 / duration
            acceleration = 60 * u * (1 - u) * (1 - 2 * u) / duration**2
            yield (position + progress * displacement, rate * displacement,
                   acceleration * displacement, yaw + progress * (heading - yaw),
                   rate * (heading - yaw), acceleration * (heading - yaw))
        position = np.asarray(destination)
        yaw = heading

    # Ramp into and out of the constant-rate vertical descent.
    descent_rate = 0.009
    ramp_time = 2
    ramp_down_start = 1 / descent_rate
    landing_duration = ramp_down_start + ramp_time
    for index in range(round((landing_duration + 3) / dt)):
        elapsed = index * dt
        if elapsed < ramp_time:
            speed = descent_rate * elapsed / ramp_time
            altitude = 1 - speed * elapsed / 2
            acceleration = -descent_rate / ramp_time
        elif elapsed < ramp_down_start:
            speed = descent_rate
            altitude = 1 - speed * (elapsed - ramp_time / 2)
            acceleration = 0
        elif elapsed < landing_duration:
            remaining = landing_duration - elapsed
            speed = descent_rate * remaining / ramp_time
            altitude = speed * remaining / 2
            acceleration = descent_rate / ramp_time
        else:
            # A small downward command lets the ground filter terminate the landing.
            speed, altitude, acceleration = 0, -0.002, 0
        yield (np.array((position[0], position[1], altitude)), (0, 0, -speed),
               (0, 0, acceleration), yaw, 0, 0)


def motor_duties(model, flight, voltage, reference):
    """Convert a trajectory reference into four motor duty commands."""
    position, velocity, acceleration, yaw, yaw_rate, yaw_acceleration = reference
    # Position and velocity errors correct the reference acceleration.
    desired_acceleration = (acceleration + 1.6 * (position - flight.position_m)
                            + 2.4 * (np.asarray(velocity) - flight.velocity_m_s))
    ax, ay, az = desired_acceleration
    vertical = max(1.0, model.frame.gravity_m_s2 + az)
    forward = cos(yaw) * ax + sin(yaw) * ay
    lateral = sin(yaw) * ax - cos(yaw) * ay
    roll, pitch, heading = flight.euler_rad
    # The attitude loop turns angle and rate errors into roll, pitch, and yaw moments.
    errors = (atan2(lateral, sqrt(vertical**2 + forward**2)) - roll,
              atan2(forward, vertical) - pitch,
              atan2(sin(yaw - heading), cos(yaw - heading)))
    dl, dm, dn = (
        inertia * (feedforward + 36 * error + 10 * (target - rate))
        for inertia, error, target, rate, feedforward in zip(
            model.frame.inertia_kg_m2, errors, (0, 0, yaw_rate),
            euler_rates(flight.euler_rad, flight.body_rates_rad_s), (0, 0, yaw_acceleration))
    )
    thrust = model.frame.mass_kg * vertical / max(0.5, cos(roll) * cos(pitch))
    # Allocate the thrust and moments across the four rotors.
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
        speed = min(model.propeller.max_speed_rad_s,
                    sqrt(max(0, rotor_thrust / local_kt - dn * sign / (4 * kq))))
        _, torque = model.propeller.loads(speed, inflow)
        motor_voltage = model.motor.voltage_for_load(speed, torque)
        # Limit voltage above the current back EMF during ground spin-up.
        if flight.position_m[2] == 0:
            motor_voltage = min(motor_voltage, model.motor.back_emf_v_s_rad * rotor_speed + 1.2)
        duties.append(min(1, motor_voltage / voltage))
    return duties


def simulate_mission(model, dt=0.02):
    """Return the flight and reference histories at touchdown.

    Flight rows store time, XYZ, ground speed, yaw, vertical speed, pack voltage,
    roll, pitch, and pack energy. Reference rows store time, XYZ, ground speed,
    yaw, and vertical speed. Angles in both histories are in degrees.
    """
    actual, commanded, _ = run_mission(model, model.battery.initial_state(), dt)
    return actual, commanded


def run_mission(model, battery, dt=0.02):
    """Return flight history, reference history, and final battery state."""
    flight = FlightState()
    actual, commanded = [], []
    airborne = False
    for index, reference in enumerate(mission_reference(dt)):
        time = index * dt
        position, velocity, _, yaw, _, _ = reference
        actual.append((time, *flight.position_m, np.linalg.norm(flight.velocity_m_s[:2]),
                       np.degrees(flight.euler_rad[2]), flight.velocity_m_s[2], battery.voltage_v,
                       *np.degrees(flight.euler_rad[:2]), battery.energy_j))
        commanded.append((time, *position, np.linalg.norm(velocity[:2]), np.degrees(yaw), velocity[2]))
        altitude = flight.position_m[2]
        if battery.disarmed:
            raise RuntimeError(f"Battery cutoff at {time:.2f} s during the mission.")
        if airborne and altitude == 0:
            return np.array(actual), np.array(commanded), battery
        airborne |= altitude > 0
        duties = motor_duties(model, flight, battery.voltage_v, reference)
        result = model.step(flight, battery, duties, dt)
        flight, battery = result.flight, result.battery
    raise RuntimeError("The simulated quadrotor did not reach touchdown.")
