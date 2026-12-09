"""Run all three performance goals on a single simulated battery charge."""

import csv
from io import StringIO
from pathlib import Path

from .circular_flight import run_circle
from .mission import run_mission
from .simulate import load_model, run_hover


def main():
    model = load_model(Path("configs/quadrotor_example.json"))
    battery = model.battery.initial_state()
    cutoff = model.battery.cells * model.battery.min_cell_voltage_v
    hover_log = StringIO()

    hover_time, _, after_hover = run_hover(
        model, 120, 0.02, csv.writer(hover_log), battery=battery
    )
    if after_hover.disarmed:
        raise SystemExit(f"Battery cutoff during hover at {hover_time:.2f} s.")
    hover_log.seek(0)
    hover_min_voltage = min(float(row["battery_voltage_v"]) for row in csv.DictReader(hover_log))

    circle, after_circle = run_circle(model, after_hover)
    mission, _, after_mission = run_mission(model, after_circle)
    minimum_voltage = min(hover_min_voltage, circle[:, -2].min(), mission[:, 7].min())

    print("Goal           Time (s)   Energy (kJ)   Final voltage (V)")
    for goal, duration, start, end in (
        ("Hover", hover_time, battery, after_hover),
        ("Circle", circle[-1, 0], after_hover, after_circle),
        ("Mission", mission[-1, 0], after_circle, after_mission),
    ):
        print(f"{goal:<12} {duration:>9.2f} {((end.energy_j - start.energy_j) / 1000):>13.3f}"
              f" {end.voltage_v:>19.3f}")
    print(f"Total: {hover_time + circle[-1, 0] + mission[-1, 0]:.2f} s, "
          f"{after_mission.energy_j / 1000:.3f} kJ ({after_mission.energy_j / 3600:.3f} Wh).")
    print(f"Minimum pack voltage: {minimum_voltage:.3f} V (cutoff {cutoff:.2f} V). "
          f"Final depth of discharge: {after_mission.depth_of_discharge:.1%}.")


if __name__ == "__main__":
    main()
