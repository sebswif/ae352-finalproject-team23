"""Regenerate the three hover and circular-flight figures with Matplotlib."""

import csv
from io import StringIO
from math import atan2, cos, pi, sin, sqrt
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from .quadrotor import FlightState, SPIN_SIGNS, circle_rotor_speeds, circle_trim, euler_rates
from .simulate import load_model, run_hover

TEAL = "#007c83"
SLATE = "#64748b"


def hover_data(model):
    log = StringIO()
    run_hover(model, 120, 0.02, csv.writer(log))
    log.seek(0)
    return np.array([[float(row[key]) for key in ("time_s", "x_m", "y_m", "z_m")]
                     for row in csv.DictReader(log)])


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
        rows.append((time, *flight.position_m, np.linalg.norm(flight.velocity_m_s)))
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


def tracking_axis(axis, time, values, target, ylabel, limits, yticks):
    axis.plot(time, values, color=TEAL, linewidth=2.2, label="Simulation")
    axis.axhline(target, color=SLATE, linestyle="--", linewidth=1, label="Target")
    axis.set(xlim=(0, time[-1]), ylim=limits, yticks=yticks, ylabel=ylabel)
    axis.ticklabel_format(axis="y", style="plain", useOffset=False)
    axis.spines[["top", "right"]].set_visible(False)
    axis.grid(axis="y", alpha=0.22)


def ground_plane(axis, half_width):
    x, y = np.meshgrid([-half_width, half_width], [-half_width, half_width])
    axis.plot_surface(x, y, np.zeros_like(x), color="#bbcbd8", alpha=0.25)


def plot_hover(data, output):
    time, x, y, z = data.T
    altitude_options = (time, z, 1, "Altitude (m)", (0, 1.2), np.linspace(0, 1.2, 7))
    figure, axis = plt.subplots(figsize=(8.2, 4.4), layout="constrained")
    tracking_axis(axis, *altitude_options)
    axis.set(xlabel="Time (s)", xticks=np.arange(0, 121, 20))
    axis.set_title("Simulated hover altitude", loc="left", fontweight="bold")
    axis.legend(frameon=False, loc="lower right")
    figure.savefig(output / "hover_altitude_vs_time.png", dpi=180)
    plt.close(figure)

    figure = plt.figure(figsize=(10.5, 5.1))
    figure.suptitle("Simulated hover at 1 meter", fontsize=20, fontweight="bold", y=0.96)
    spatial = figure.add_axes([0.055, 0.13, 0.39, 0.71], projection="3d")
    ground_plane(spatial, 0.5)
    spatial.plot([0, 0], [0, 0], [0, 1], ":", color=SLATE)
    spatial.plot(x, y, z, color=TEAL)
    spatial.scatter(x[-1], y[-1], z[-1], color=TEAL, s=65, depthshade=False)
    spatial.text(0, 0, 1.10, "1 m target", ha="center", color=TEAL)
    spatial.set(xlim=(-0.5, 0.5), ylim=(-0.5, 0.5), zlim=(0, 1.22),
                xlabel="x (m)", ylabel="y (m)", zlabel="Altitude (m)",
                xticks=[-0.5, 0, 0.5], yticks=[0, 0.5], zticks=[0, 0.5, 1])
    spatial.set_title("3D position", loc="left", fontweight="bold")
    axis = figure.add_axes([0.56, 0.18, 0.40, 0.62])
    tracking_axis(axis, *altitude_options)
    axis.set(xlabel="Time (s)", xticks=np.arange(0, 121, 30))
    axis.set_title("Altitude vs. time", loc="left", fontweight="bold", pad=12)
    axis.legend(frameon=False, loc="lower right")
    figure.savefig(output / "hover_3d.png", dpi=180)
    plt.close(figure)


def plot_circle(data, output):
    time, x, y, z, speed = data.T
    figure = plt.figure(figsize=(11.5, 7.1))
    figure.suptitle("Simulated circular flight", fontsize=22, fontweight="bold", y=0.96)
    spatial = figure.add_axes([0.055, 0.13, 0.41, 0.72], projection="3d")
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
        axis = figure.add_axes([0.61, 0.66 - 0.26 * index, 0.35, 0.21])
        tracking_axis(axis, time, values, target, label, (target - 0.006, target + 0.006),
                      [target - 0.004, target, target + 0.004])
        axis.set_xticks([0, 15, 30, 45, 60])
        if index == 0:
            axis.set_title("Tracking over 60 seconds", loc="left", fontweight="bold", pad=10)
            axis.legend(frameon=False, loc="upper right", ncols=2)
        if index < 2:
            axis.tick_params(labelbottom=False)
        else:
            axis.set_xlabel("Time (s)")
    figure.savefig(output / "circular_flight.png", dpi=180)
    plt.close(figure)


def main():
    model = load_model(Path("configs/quadrotor_example.json"))
    output = Path("plots")
    output.mkdir(exist_ok=True)
    plot_hover(hover_data(model), output)
    plot_circle(circle_data(model), output)


if __name__ == "__main__":
    main()
