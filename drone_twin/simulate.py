"""Evaluate the draft's hover and circular-flight reference cases."""

import argparse
import csv
import json
from dataclasses import asdict
from math import isfinite, tau
from pathlib import Path

from .propulsion import Battery, Motor, Propeller
from .quadrotor import (
    Airframe, FlightState, Quadrotor, circle_rotor_speeds, circle_trim, cylinder_and_hub_inertia,
)


def convert_config_units(values, conversions):
    """Convert scaled input units while accepting existing SI fields."""
    values = values.copy()
    for source, target, divisor in conversions:
        if source not in values:
            continue
        if target in values:
            raise ValueError(f"Set either {source} or {target}.")
        value = values.pop(source)
        values[target] = ([coefficient / divisor for coefficient in value]
                          if isinstance(value, list) else value / divisor)
    return values


def load_model(path):
    config = json.loads(path.read_text(encoding="utf-8-sig"))
    frame = convert_config_units(config["frame"], [("arm_mm", "arm_m", 1000)])
    if "inertia_kg_m2" not in frame:
        geometry = convert_config_units(config["inertia_geometry"], [
            ("fuselage_mass_g", "fuselage_mass", 1000),
            ("radius_mm", "radius", 1000),
            ("height_mm", "height", 1000),
            ("hub_mass_g", "hub_mass", 1000),
        ])
        frame["inertia_kg_m2"] = cylinder_and_hub_inertia(**geometry, arm=frame["arm_m"])
    propeller = convert_config_units(config["propeller"], [
        ("radius_mm", "radius_m", 1000),
        ("pitch_to_diameter_percent", "pitch_to_diameter", 100),
        ("blade_chord_mm", "blade_chord_m", 1000),
    ])
    motor = convert_config_units(config["motor"], [
        ("resistance_milliohm", "resistance_ohm", 1000),
        ("torque_constant_mnm_a", "torque_constant_nm_a", 1000),
        ("back_emf_mv_s_rad", "back_emf_v_s_rad", 1000),
        ("spool_time_ms", "spool_time_s", 1000),
        ("esc_efficiency_percent", "esc_efficiency", 100),
    ])
    if "speed_constant_rpm_per_v" in motor:
        if "back_emf_v_s_rad" in motor:
            raise ValueError("Set either speed_constant_rpm_per_v or a back-EMF constant.")
        speed_constant = motor.pop("speed_constant_rpm_per_v")
        if not isfinite(speed_constant) or speed_constant <= 0:
            raise ValueError("Motor speed constant must be finite and positive.")
        motor["back_emf_v_s_rad"] = 60 / (tau * speed_constant)
    battery = convert_config_units(config["battery"], [
        ("capacity_mah", "capacity_ah", 1000),
        ("resistance_milliohm", "resistance_ohm", 1000),
        ("cell_ocv_coefficients_mv", "cell_ocv_coefficients", 1000),
        ("min_cell_voltage_mv", "min_cell_voltage_v", 1000),
    ])
    return Quadrotor(Airframe(**frame), Propeller(**propeller), Motor(**motor), Battery(**battery))


def run_hover(model, duration, dt, writer, *, battery=None):
    speed = model.hover_speed()
    if speed > model.propeller.max_speed_rad_s:
        raise ValueError("Hover trim exceeds the propeller tip-speed limit.")
    flight = FlightState(position_m=(0, 0, 1), rotor_speeds_rad_s=(speed,) * 4)
    if battery is None:
        battery = model.battery.initial_state()
    if battery.disarmed or model.hover_throttle(battery.voltage_v) >= 1:
        raise ValueError("The initial battery voltage provides no throttle margin for hover.")
    writer.writerow([
        "time_s", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s",
        "roll_rad", "pitch_rad", "yaw_rad", "p_rad_s", "q_rad_s", "r_rad_s",
        "omega_1_rad_s", "omega_2_rad_s", "omega_3_rad_s", "omega_4_rad_s",
        "throttle", "battery_voltage_v", "battery_current_a", "depth_of_discharge",
        "energy_j", "disarmed",
    ])
    time = 0.0
    current = 0.0
    step_number = 0
    while True:
        duty = 0.0 if battery.disarmed else model.hover_throttle(battery.voltage_v)
        writer.writerow([
            time, *flight.position_m, *flight.velocity_m_s, *flight.euler_rad,
            *flight.body_rates_rad_s, *flight.rotor_speeds_rad_s, duty, battery.voltage_v,
            current, battery.depth_of_discharge, battery.energy_j, battery.disarmed,
        ])
        if time >= duration or battery.disarmed:
            break
        step_number += 1
        next_time = min(step_number * dt, duration)
        result = model.step(flight, battery, (duty,) * 4, next_time - time)
        flight, battery, current = result.flight, result.battery, result.current_a
        time = next_time
    return time, flight, battery


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=("hover", "circle-trim"))
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--duration", type=float, default=120.0)
    parser.add_argument("--dt", type=float, default=0.02)
    args = parser.parse_args()
    try:
        model = load_model(args.config)
        if args.case == "circle-trim":
            trim = circle_trim(model.frame)
            result = asdict(trim)
            result["rotor_speeds_rad_s"] = circle_rotor_speeds(model, trim)
            print(json.dumps(result, indent=2))
            return
        if args.output is None or args.output.resolve() == args.config.resolve():
            raise ValueError("Hover requires an output CSV path distinct from the config path.")
        if not all(isfinite(value) and value > 0 for value in (args.duration, args.dt)):
            raise ValueError("Duration and step size must be finite and positive.")
        with args.output.open("w", encoding="utf-8", newline="") as stream:
            time, flight, battery = run_hover(model, args.duration, args.dt, csv.writer(stream))
    except (OSError, TypeError, ValueError, KeyError, ArithmeticError) as error:
        parser.error(str(error))
    print(f"Simulated {time:g} s. Final altitude {flight.position_m[2]:.3f} m, "
          f"pack {battery.voltage_v:.3f} V, energy {battery.energy_j:.1f} J.")
    if battery.disarmed:
        print("Battery cutoff reached.")


if __name__ == "__main__":
    main()
