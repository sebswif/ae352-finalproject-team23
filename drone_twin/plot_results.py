"""Regenerate the 3D hover and circular-flight figures with Matplotlib."""

from .plot_circular_flight import circle_data, plot_circle
from .plot_helpers import hover_data, plot_inputs
from .plot_hover_3d import plot_hover_3d


def main():
    model, output = plot_inputs()
    plot_hover_3d(hover_data(model), output)
    plot_circle(circle_data(model), output)


if __name__ == "__main__":
    main()
