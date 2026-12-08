"""Simulate circular flight and generate the tracking figure."""

from math import atan2, cos, pi, sin, sqrt

import matplotlib.pyplot as plt
import numpy as np

from .plot_helpers import TEAL, ground_plane, plot_inputs, tracking_axis
from .quadrotor import FlightState, SPIN_SIGNS, circle_rotor_speeds, circle_trim, euler_rates


def circle_data(model):
    trim = circle_trim(model.frame)
    base_speeds = circle_rotor_speeds(model, trim)
    flight = FlightState((2, 0, 1), (0, 0.5, 0), (trim.roll_rad, 0, pi / 2),
                         trim.body_rates_rad_s, base_speeds)
    battery = model.battery.initial_state()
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
        dl, dm, dn = (
            inertia * (36 * error + 10 * (target - rate))
            for inertia, error, target, rate in
            zip(model.frame.inertia_kg_m2, errors, (0, 0, trim.yaw_rate_rad_s), rates)
        )
        duties = []
        for base, (hx, hy, _), sign, inflow in zip(
                base_speeds, model.frame.hubs, SPIN_SIGNS, model.hub_velocities(flight)):
            thrust_delta = (model.frame.mass_kg * az + (dl * hy - dm * hx) / lever_squared) / 4
            speed = sqrt(max(0, base**2 + thrust_delta / kt - dn * sign / (4 * kq)))
            _, torque = model.propeller.loads(speed, inflow)
            voltage = (model.motor.back_emf_v_s_rad * speed
                       + model.motor.resistance_ohm * torque / model.motor.torque_constant_nm_a)
            duties.append(min(1, voltage / battery.voltage_v))
        result = model.step(flight, battery, duties, dt)
        flight, battery = result.flight, result.battery
        if battery.disarmed:
            raise RuntimeError("Battery cutoff before the circular-flight run completed.")
    return np.array(rows)


def plot_circle(data, output):
    time, x, y, z, speed = data[:, :5].T
    figure = plt.figure(figsize=(16, 7.1))
    figure.suptitle("Simulated circular flight", fontsize=22, fontweight="bold", y=0.96)
    spatial = figure.add_axes([0.03, 0.13, 0.265, 0.72], projection="3d")
    ground_plane(spatial, 2.4)
    spatial.plot(x, y, z, color=TEAL, linewidth=2)
    spatial.scatter(x[0], y[0], z[0], color=TEAL, s=36, label="Start")
    spatial.scatter(x[-1], y[-1], z[-1], color="#aa5128", marker="s", s=36, label="Finish")
    spatial.set(xlabel="x (m)", ylabel="y (m)", zlabel="Altitude (m)",
                xlim=(-2.5, 2.5), ylim=(-2.5, 2.5), zlim=(0, 1.6),
                xticks=[-2, 0, 2], yticks=[-2, 0, 2], zticks=[0, 0.5, 1, 1.5])
    spatial.set_box_aspect((1, 1, 0.56))
    spatial.set_title("3D flight path", loc="left", fontweight="bold", pad=10)
    spatial.legend(frameon=False, loc="upper right")
    series = (("Radius (m)", np.hypot(x, y), 2), ("Altitude (m)", z, 1),
              ("Speed (m/s)", speed, 0.5))
    for index, (label, values, target) in enumerate(series):
        axis = figure.add_axes([0.405, 0.72 - 0.195 * index, 0.225, 0.15])
        tracking_axis(axis, time, values, target, label, (target - 0.006, target + 0.006),
                      [target - 0.004, target, target + 0.004])
        axis.set_xticks([0, 15, 30, 45, 60])
        if index == 0:
            axis.set_title("Tracking over 60 seconds", loc="left", fontweight="bold", pad=10)
            axis.legend(frameon=False, loc="upper right", ncols=2)
        axis.tick_params(labelbottom=False)
    horizontal = figure.add_axes([0.405, 0.135, 0.225, 0.15])
    horizontal.plot(time, x, label="x", color=TEAL)
    horizontal.plot(time, y, "--", label="y", color="#0047a8")
    horizontal.set(xlabel="Time (s)", ylabel="Position (m)", xlim=(0, 60),
                   xticks=[0, 15, 30, 45, 60])
    horizontal.spines[["top", "right"]].set_visible(False)
    horizontal.grid(alpha=0.22)
    horizontal.legend(frameon=False, ncols=2, loc="upper right")
    angles = np.degrees(data[:, 5:8])
    for index, (label, color) in enumerate((
        ("Roll", "#0047a8"), ("Pitch", "#b24100"), ("Yaw", "#171717"),
    )):
        attitude = figure.add_axes([0.70, 0.66 - 0.26 * index, 0.27, 0.21])
        attitude.plot(time, angles[:, index], color=color, linewidth=2)
        attitude.set(xlim=(0, 60), xticks=[0, 15, 30, 45, 60], ylabel=f"{label} (°)")
        attitude.spines[["top", "right"]].set_visible(False)
        attitude.grid(alpha=0.22)
        if index < 2:
            center = round(angles[0, index], 2)
            attitude.set(ylim=(center - 0.10, center + 0.10),
                         yticks=[center - 0.08, center, center + 0.08])
            attitude.tick_params(labelbottom=False)
        else:
            attitude.set_xlabel("Time (s)")
        if index == 0:
            attitude.set_title("Euler angles vs. time", loc="left", fontweight="bold", pad=10)
    figure.savefig(output / "circular_flight.png", dpi=180)
    plt.close(figure)



def main():
    model, output = plot_inputs()
    data = circle_data(model)
    plot_circle(data, output)


if __name__ == "__main__":
    main()
