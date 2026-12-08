"""Plot the simulated two-leg flight mission and commanded trajectory."""

import matplotlib.pyplot as plt
import numpy as np

from .mission import DESCENT_START_S, LEG_PHASES, PHASES, simulate_mission
from .plot_helpers import SLATE, TEAL, plot_inputs


def plot_mission(actual, commanded, output):
    figure = plt.figure(figsize=(16, 9), layout="constrained")
    figure.suptitle("Two-leg flight mission", fontsize=21, fontweight="bold")
    grid = figure.add_gridspec(3, 3, width_ratios=(1.15, 1, 1), wspace=0.13)
    left = grid[:, 0].subgridspec(4, 1, height_ratios=(4, 1.5, 1.5, 0.85))
    path = figure.add_subplot(left[0], projection="3d")
    path.grid(True)
    leg_summary = figure.add_subplot(left[3])
    leg_summary.set_axis_off()
    reference_z = np.maximum(commanded[:, 3], 0)
    path.plot(commanded[:, 1], commanded[:, 2], reference_z, "--", color=SLATE,
              linewidth=1.5, label="Commanded")
    path.plot(*actual[:, 1:4].T, color=TEAL, linewidth=2, label="Simulated")
    path.scatter(*actual[[0, -1], 1:4].T, color=TEAL, s=25)
    path.legend(loc="upper left", frameon=False)
    path.set(xlabel="x (m)", ylabel="y (m)", zlabel="Altitude (m)",
             xlim=(-0.5, 5.5), ylim=(-0.5, 5.5), zlim=(0, 1.25),
             zticks=[0, 0.5, 1])
    path.set_box_aspect((1, 1, 0.55))
    path.set_title("Vertical takeoff → two 5 m legs → vertical landing",
                   loc="left", fontweight="bold")

    time = actual[:, 0]
    phase_boundaries = np.r_[0, np.cumsum([duration for duration, _, _ in PHASES])]
    for row, (column, label) in enumerate(((1, "x"), (2, "y"))):
        axis = figure.add_subplot(left[row + 1])
        axis.plot(time, actual[:, column], color=TEAL, linewidth=2, label="Simulated")
        axis.plot(time, commanded[:, column], "--", color=SLATE, linewidth=1.2,
                  label="Commanded")
        axis.set(xlim=(0, time[-1]), yticks=range(6), ylabel=f"{label} (m)")
        lower = min(0, actual[:, column].min(), commanded[:, column].min())
        upper = max(5, actual[:, column].max(), commanded[:, column].max())
        axis.set_ylim(lower - 0.1, upper + 0.1)
        axis.spines[["top", "right"]].set_visible(False)
        axis.grid(alpha=0.22)
        if row == 0:
            axis.set_title("Horizontal position vs. time", loc="left", fontweight="bold")
            axis.legend(frameon=False, loc="lower right", ncols=2)
            axis.tick_params(labelbottom=False)
        else:
            axis.set_xlabel("Time (s)")
    leg_summary.text(0.03, 0.92, "Simulated horizontal legs", fontweight="bold", va="top")
    for leg_number, phase in enumerate(LEG_PHASES, start=1):
        start, finish = phase_boundaries[phase:phase + 2]
        leg = actual[(time >= start) & (time <= finish)]
        distance = np.linalg.norm(leg[-1, 1:3] - leg[0, 1:3])
        mean_speed = np.sum(np.diff(leg[:, 0]) * (leg[:-1, 4] + leg[1:, 4]) / 2) / (finish - start)
        leg_summary.text(0.03, 0.64 - 0.25 * (leg_number - 1),
                         f"Leg {leg_number}: {distance:.0f} m straight-line distance"
                         f"  ·  {mean_speed:.2f} m/s average", va="top")

    panels = (
        (actual[:, 3], reference_z, "Altitude (m)", (0, time[-1])),
        (actual[:, 4], commanded[:, 4], "Ground speed (m/s)", (0, DESCENT_START_S)),
        (-100 * actual[:, 6], -100 * commanded[:, 6], "Descent speed (cm/s)",
         (DESCENT_START_S, time[-1])),
    )
    peak_descent = -100 * actual[time >= DESCENT_START_S, 6].min()
    titles = ("Climb to 1 m and hold through both legs",
              "1 m/s average goal on the first leg · hover after each leg",
              f"Peak descent {peak_descent:.3f} cm/s · limit 1.000 cm/s")
    for row, (values, reference, label, limits) in enumerate(panels):
        axis = figure.add_subplot(grid[row, 1])
        visible = (time >= limits[0]) & (time <= limits[1])
        axis.plot(time[visible], values[visible], color=TEAL, linewidth=2, label="Simulated")
        axis.plot(time[visible], reference[visible], "--", color=SLATE, linewidth=1.2,
                  label="Commanded")
        axis.set(xlabel="Time (s)", ylabel=label, xlim=limits)
        axis.set_title(titles[row], loc="left", fontsize=10, fontweight="bold")
        axis.spines[["top", "right"]].set_visible(False)
        axis.grid(alpha=0.22)
        if row == 0:
            axis.set_yticks([0, 0.5, 1])
        elif row == 2:
            axis.axhline(1, color="#aa5128", linestyle=":", label="1 cm/s limit")
            axis.set_ylim(top=1.12)
            axis.legend(loc="lower center", frameon=False, fontsize=9)

    for row, (label, column, color) in enumerate((
        ("Yaw", 5, "#171717"),
        ("Roll", 8, "#0047a8"),
        ("Pitch", 9, "#b24100"),
    )):
        axis = figure.add_subplot(grid[row, 2])
        axis.plot(time, actual[:, column], color=color, linewidth=1.8,
                  label="Simulated")
        if row != 0:
            for boundary in phase_boundaries[1:]:
                axis.axvline(boundary, color=SLATE, alpha=0.25, linewidth=0.8)
        end_time = time[-1] if row == 0 else DESCENT_START_S
        axis.set(xlim=(0, end_time), xlabel="Time (s)", ylabel=f"{label} (°)")
        axis.spines[["top", "right"]].set_visible(False)
        axis.grid(alpha=0.22)
        if row == 0:
            axis.plot(time, commanded[:, 5], "--", color=SLATE, label="Commanded")
            axis.set_title("Euler angles vs. time", loc="left", fontweight="bold")
            axis.legend(loc="lower right", frameon=False, fontsize=9)
    figure.savefig(output / "flight_mission.png", dpi=180)
    plt.close(figure)


def main():
    model, output = plot_inputs()
    actual, commanded = simulate_mission(model)
    plot_mission(actual, commanded, output)
    descent = actual[actual[:, 0] >= DESCENT_START_S]
    print(f"Touchdown at {actual[-1, 0]:.2f} s. Peak descent speed "
          f"{-100 * descent[:, 6].min():.3f} cm/s; "
          f"final battery voltage {actual[-1, 7]:.2f} V; "
          f"energy used {actual[-1, 10] / 1000:.3f} kJ.")


if __name__ == "__main__":
    main()
