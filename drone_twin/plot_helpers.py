"""Shared model loading and figure helpers."""

import csv
from io import StringIO
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

from .simulate import load_model, run_hover

TEAL = "#007c83"
SLATE = "#64748b"


def hover_data(model):
    log = StringIO()
    run_hover(model, 120, 0.02, csv.writer(log))
    log.seek(0)
    columns = ("time_s", "x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")
    return np.array([[float(row[key]) for key in columns]
                     for row in csv.DictReader(log)])


def plot_euler_angles(time, angles_deg, title, output, phase_boundaries=(),
                      labels=("Roll", "Pitch", "Yaw")):
    figure, axis = plt.subplots(figsize=(9, 5), layout="constrained")
    figure.suptitle(title, fontsize=18, fontweight="bold")
    euler_axis(axis, time, angles_deg, phase_boundaries, labels)
    figure.savefig(output, dpi=180)
    plt.close(figure)


def euler_axis(axis, time, angles_deg, phase_boundaries=(), labels=("Roll", "Pitch", "Yaw")):
    styles = (("#0047a8", "-", 3.5), ("#b24100", "--", 2.2), ("#171717", ":", 1.6))
    for values, label, (color, linestyle, width) in zip(angles_deg.T, labels, styles):
        axis.plot(time, values, label=label, color=color, linestyle=linestyle, linewidth=width)
    for boundary in phase_boundaries:
        axis.axvline(boundary, color=SLATE, linewidth=0.8, alpha=0.4, zorder=0)
    axis.set(xlabel="Time (s)", ylabel="Euler angle (°)", xlim=(time[0], time[-1]))
    axis.ticklabel_format(axis="y", style="plain", useOffset=False)
    axis.spines[["top", "right"]].set_visible(False)
    axis.grid(alpha=0.22)
    axis.legend(loc="upper left", frameon=False, ncols=3)


def tracking_axis(axis, time, values, target, ylabel, limits, yticks):
    axis.plot(time, values, color=TEAL, linewidth=2.2, label="Simulation")
    axis.axhline(target, color=SLATE, linestyle="--", linewidth=1, label="Target")
    axis.set(xlim=(0, time[-1]), ylim=limits, yticks=yticks, ylabel=ylabel)
    axis.ticklabel_format(axis="y", style="plain", useOffset=False)
    axis.spines[["top", "right"]].set_visible(False)
    axis.grid(alpha=0.22)


def ground_plane(axis, half_width):
    axis.grid(True)
    x, y = np.meshgrid([-half_width, half_width], [-half_width, half_width])
    axis.plot_surface(x, y, np.zeros_like(x), color="#bbcbd8", alpha=0.25)



def plot_inputs():
    model = load_model(Path("configs/quadrotor_example.json"))
    output = Path("plots")
    output.mkdir(exist_ok=True)
    return model, output
