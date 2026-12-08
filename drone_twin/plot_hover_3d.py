"""Generate the 3D hover and altitude tracking figure."""

import matplotlib.pyplot as plt
import numpy as np

from .plot_helpers import (
    SLATE, TEAL, ground_plane, hover_data, plot_euler_angles, plot_inputs, tracking_axis,
)


def plot_hover_3d(data, output):
    time, x, y, z = data[:, :4].T
    altitude_options = (time, z, 1, "Altitude (m)", (0, 1.2), np.linspace(0, 1.2, 7))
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



def main():
    model, output = plot_inputs()
    data = hover_data(model)
    plot_hover_3d(data, output)
    plot_euler_angles(data[:, 0], np.degrees(data[:, 4:7]), "Hover attitude",
                      output / "hover_euler_angles.png")


if __name__ == "__main__":
    main()
