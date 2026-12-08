"""Generate the 3D hover and altitude tracking figure."""

import matplotlib.pyplot as plt
import numpy as np

from .plot_helpers import (
    SLATE, TEAL, ground_plane, hover_data, plot_inputs, tracking_axis,
)


def plot_hover_3d(data, output):
    time, x, y, z = data[:, :4].T
    figure = plt.figure(figsize=(10.5, 6.2))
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
    for index, (values, label, target) in enumerate(((x, "x", 0), (y, "y", 0), (z, "z", 1))):
        axis = figure.add_axes([0.56, 0.66 - 0.26 * index, 0.40, 0.21])
        tracking_axis(axis, time, values, target, f"{label} (m)",
                      (target - 0.06, target + 0.06), [target - 0.04, target, target + 0.04])
        axis.set_xticks(np.arange(0, 121, 30))
        if index == 0:
            axis.set_title("Position vs. time", loc="left", fontweight="bold", pad=12)
            axis.legend(frameon=False, loc="upper right", ncols=2)
        if index < 2:
            axis.tick_params(labelbottom=False)
        else:
            axis.set_xlabel("Time (s)")
    figure.savefig(output / "hover_3d.png", dpi=180)
    plt.close(figure)



def main():
    model, output = plot_inputs()
    data = hover_data(model)
    plot_hover_3d(data, output)


if __name__ == "__main__":
    main()
