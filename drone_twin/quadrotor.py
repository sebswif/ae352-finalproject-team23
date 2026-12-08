"""Six-degree-of-freedom FLU rigid body and analytical trims from the report."""

from dataclasses import dataclass
from math import asin, cos, exp, hypot, isfinite, pi, sin, sqrt

from .propulsion import Battery, BatteryState, Motor, Propeller, bisect_zero

Vector = tuple[float, float, float]
RotorValues = tuple[float, float, float, float]
ZERO = (0.0, 0.0, 0.0)
AT_REST = (0.0, 0.0, 0.0, 0.0)
SPIN_SIGNS = (1, -1, 1, -1)


def cross(a, b):
    ax, ay, az = a
    bx, by, bz = b
    return ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx


def rotation_321(euler):
    roll, pitch, yaw = euler
    sr, cr = sin(roll), cos(roll)
    sp, cp = sin(pitch), cos(pitch)
    sy, cy = sin(yaw), cos(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def euler_rates(euler, body_rates):
    roll, pitch, _ = euler
    p, q, r = body_rates
    cp = cos(pitch)
    if abs(cp) < 1e-6:
        raise ValueError("Pitch is too close to the 3-2-1 Euler singularity.")
    yaw_rate = (sin(roll) * q + cos(roll) * r) / cp
    return p + sin(pitch) * yaw_rate, cos(roll) * q - sin(roll) * r, yaw_rate


def cylinder_and_hub_inertia(fuselage_mass, radius, height, hub_mass, arm):
    transverse = fuselage_mass * (3 * radius**2 + height**2) / 12 + 2 * hub_mass * arm**2
    axial = fuselage_mass * radius**2 / 2 + 4 * hub_mass * arm**2
    return transverse, transverse, axial


@dataclass(frozen=True)
class Airframe:
    mass_kg: float
    arm_m: float
    inertia_kg_m2: Vector
    gravity_m_s2: float = 9.81

    @property
    def hubs(self):
        a = self.arm_m / sqrt(2)
        # Front-left, rear-left, rear-right, front-right, viewed from above.
        return (a, a, 0), (-a, a, 0), (-a, -a, 0), (a, -a, 0)


@dataclass(frozen=True)
class FlightState:
    position_m: Vector = ZERO
    velocity_m_s: Vector = ZERO
    euler_rad: Vector = ZERO
    body_rates_rad_s: Vector = ZERO
    rotor_speeds_rad_s: RotorValues = AT_REST


@dataclass(frozen=True)
class StepResult:
    flight: FlightState
    battery: BatteryState
    current_a: float


@dataclass(frozen=True)
class Quadrotor:
    frame: Airframe
    propeller: Propeller
    motor: Motor
    battery: Battery

    def hub_velocities(self, flight):
        rotation = rotation_321(flight.euler_rad)
        body_velocity = tuple(sum(a * b for a, b in zip(column, flight.velocity_m_s))
                              for column in zip(*rotation))
        return tuple(tuple(a + b for a, b in zip(body_velocity, cross(flight.body_rates_rad_s, hub)))
                     for hub in self.frame.hubs)

    def rotor_wrench(self, flight):
        loads = [self.propeller.loads(speed, velocity) for speed, velocity in
                 zip(flight.rotor_speeds_rad_s, self.hub_velocities(flight))]
        thrust = sum(force for force, _ in loads)
        roll = sum(hub[1] * force for hub, (force, _) in zip(self.frame.hubs, loads))
        pitch = -sum(hub[0] * force for hub, (force, _) in zip(self.frame.hubs, loads))
        yaw = -sum(sign * torque for sign, (_, torque) in zip(SPIN_SIGNS, loads))
        return thrust, (roll, pitch, yaw)

    def rigid_body_rates(self, flight):
        """Return the Earth-frame and body-frame derivatives of the flight state."""
        thrust, moments = self.rotor_wrench(flight)
        direction = tuple(row[2] for row in rotation_321(flight.euler_rad))
        gravity = (0, 0, self.frame.gravity_m_s2)
        acceleration = tuple(thrust * axis / self.frame.mass_kg - g
                             for axis, g in zip(direction, gravity))
        inertia = self.frame.inertia_kg_m2
        momentum = tuple(moment * rate for moment, rate in zip(inertia, flight.body_rates_rad_s))
        coupling = cross(flight.body_rates_rad_s, momentum)
        angular_acceleration = tuple((moment - offset) / principal
                                     for moment, offset, principal in zip(moments, coupling, inertia))
        return (flight.velocity_m_s, acceleration,
                euler_rates(flight.euler_rad, flight.body_rates_rad_s), angular_acceleration)

    def step(self, flight, battery, throttle, dt):
        """Advance one held four-motor duty command using midpoint rigid-body integration."""
        if not isfinite(dt) or dt <= 0:
            raise ValueError("Step duration must be finite and positive.")
        if len(throttle) != 4 or any(not 0 <= duty <= 1 for duty in throttle):
            raise ValueError("Provide four throttle duties in [0, 1].")
        if battery.disarmed:
            throttle = AT_REST
        voltages = tuple(duty * battery.voltage_v for duty in throttle)
        currents = tuple(self.motor.current(voltage, speed)
                         for voltage, speed in zip(voltages, flight.rotor_speeds_rad_s))
        current = sum(duty * amps for duty, amps in zip(throttle, currents)) / self.motor.esc_efficiency
        targets = tuple(self.motor.steady_speed(voltage, self.propeller, hub_velocity)
                        for voltage, hub_velocity in zip(voltages, self.hub_velocities(flight)))

        def advance(rates, duration, ground_contact=False):
            body_state = (flight.position_m, flight.velocity_m_s, flight.euler_rad, flight.body_rates_rad_s)
            vectors = [tuple(a + duration * b for a, b in zip(vector, rate))
                       for vector, rate in zip(body_state, rates)]
            decay = exp(-duration / self.motor.spool_time_s)
            speeds = tuple(target + (speed - target) * decay
                           for speed, target in zip(flight.rotor_speeds_rad_s, targets))
            if ground_contact and vectors[0][2] <= 0:
                x, y, _ = vectors[0]
                vx, vy, vz = vectors[1]
                vectors[:2] = [(x, y, 0.0), (vx, vy, max(0.0, vz))]
            return FlightState(*vectors, speeds)

        # An airborne step must keep its descent velocity through the midpoint
        # so that the full step can reach the ground before velocity is clamped.
        midpoint = advance(self.rigid_body_rates(flight), dt / 2,
                           ground_contact=flight.position_m[2] == 0)
        return StepResult(advance(self.rigid_body_rates(midpoint), dt, ground_contact=True),
                          self.battery.step(battery, current, dt), current)

    def hover_speed(self):
        return self.propeller.hover_speed(self.frame.mass_kg * self.frame.gravity_m_s2)

    def hover_throttle(self, pack_voltage):
        if pack_voltage <= 0:
            return 0.0
        speed = self.hover_speed()
        _, torque = self.propeller.loads(speed, ZERO)
        voltage = self.motor.voltage_for_load(speed, torque)
        return min(1.0, voltage / pack_voltage)


def hover_perturbation(frame, euler, thrust_delta, moments):
    """Return linearized earth acceleration and Euler angular acceleration at zero yaw."""
    roll, pitch, _ = euler
    acceleration = (frame.gravity_m_s2 * pitch, -frame.gravity_m_s2 * roll, thrust_delta / frame.mass_kg)
    return (acceleration,
            tuple(moment / inertia for moment, inertia in zip(moments, frame.inertia_kg_m2)))


@dataclass(frozen=True)
class CircleTrim:
    thrust_n: float
    roll_rad: float
    pitch_rad: float
    yaw_rate_rad_s: float
    body_rates_rad_s: Vector
    moments_nm: Vector


def circle_trim(frame, radius_m=2.0, speed_m_s=0.5):
    """Return the thrust and body moments for a tangent-heading counterclockwise circle."""
    weight = frame.mass_kg * frame.gravity_m_s2
    inward = frame.mass_kg * speed_m_s**2 / radius_m
    thrust = hypot(weight, inward)
    roll = -asin(inward / thrust)
    yaw_rate = speed_m_s / radius_m
    rates = (0.0, yaw_rate * sin(roll), yaw_rate * cos(roll))
    momentum = tuple(inertia * rate for inertia, rate in zip(frame.inertia_kg_m2, rates))
    return CircleTrim(thrust, roll, 0.0, yaw_rate, rates, cross(rates, momentum))


def circle_rotor_speeds(model, trim, radius_m=2.0):
    """Match the circle trim wrench using BEMT loads at the individual hubs."""
    # At beta=0 the quadrotor is on +x and travels toward +y.
    flight = FlightState(position_m=(radius_m, 0, 1),
                         velocity_m_s=(0, radius_m * trim.yaw_rate_rad_s, 0),
                         euler_rad=(trim.roll_rad, trim.pitch_rad, pi / 2),
                         body_rates_rad_s=trim.body_rates_rad_s)
    velocities = model.hub_velocities(flight)
    roll, pitch, yaw = trim.moments_nm
    lever = model.frame.arm_m / sqrt(2)
    # Adding an alternating offset preserves total thrust, roll, and pitch.
    base = tuple((trim.thrust_n + roll * y / lever**2 - pitch * x / lever**2) / 4
                 for x, y, _ in model.frame.hubs)
    max_speed = model.propeller.max_speed_rad_s
    lower, upper = -trim.thrust_n, trim.thrust_n
    for thrust, sign, velocity in zip(base, SPIN_SIGNS, velocities):
        max_thrust, _ = model.propeller.loads(max_speed, velocity)
        if sign == 1:
            lower, upper = max(lower, -thrust), min(upper, max_thrust - thrust)
        else:
            lower, upper = max(lower, thrust - max_thrust), min(upper, thrust)
    if lower > upper:
        raise ValueError("Circle trim requires thrust outside the propeller limits.")

    def speeds(offset):
        rotor_speeds = []
        for thrust, sign, velocity in zip(base, SPIN_SIGNS, velocities):
            target = thrust + sign * offset
            if target <= 0:
                rotor_speeds.append(0.0)
                continue

            def residual(speed):
                return model.propeller.loads(speed, velocity)[0] - target

            rotor_speeds.append(bisect_zero(residual, 0, max_speed))
        return tuple(rotor_speeds)

    def yaw_residual(offset):
        achieved = model.rotor_wrench(
            FlightState(flight.position_m, flight.velocity_m_s, flight.euler_rad,
                        flight.body_rates_rad_s, speeds(offset))
        )[1][2]
        return yaw - achieved

    if yaw_residual(lower) > 0 or yaw_residual(upper) < 0:
        raise ValueError("Circle trim requires yaw moment outside the propeller limits.")
    return speeds(bisect_zero(yaw_residual, lower, upper))
