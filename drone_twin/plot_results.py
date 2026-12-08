"""Regenerate the flight and attitude figures with Matplotlib."""

from . import plot_circular_flight, plot_hover_3d, plot_mission


def main():
    plot_hover_3d.main()
    plot_circular_flight.main()
    plot_mission.main()


if __name__ == "__main__":
    main()
