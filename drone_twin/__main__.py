"""Replay collective throttle through a vertical drone model."""

import argparse
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Drone:
    mass_kg: float
    max_thrust_n: float
    gravity_m_s2: float = 9.80665
    initial_altitude_m: float = 0.0
    initial_velocity_m_s: float = 0.0

    def __post_init__(self):
        if not all(math.isfinite(value) for value in vars(self).values()):
            raise ValueError("Model parameters must be finite.")
        if min(self.mass_kg, self.max_thrust_n, self.gravity_m_s2) <= 0:
            raise ValueError("Mass, maximum thrust, and gravity must be positive.")
        if self.initial_altitude_m < 0:
            raise ValueError("Initial altitude must be nonnegative.")


@dataclass(frozen=True)
class Sample:
    time_s: float
    throttle: float
    measured_altitude_m: float | None


def read_samples(path):
    samples = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if not {"time_s", "throttle"}.issubset(reader.fieldnames or ()):
            raise ValueError("Input CSV must contain time_s and throttle columns.")
        for row in reader:
            try:
                time = float(row["time_s"])
                throttle = float(row["throttle"])
                measured = row.get("measured_altitude_m")
                altitude = float(measured) if measured and measured.strip() else None
                if not math.isfinite(time) or (samples and time <= samples[-1].time_s):
                    raise ValueError("Timestamps must be finite and strictly increasing.")
                if not 0 <= throttle <= 1:
                    raise ValueError("Throttle must be between 0 and 1.")
                if altitude is not None and not math.isfinite(altitude):
                    raise ValueError("Measured altitude must be finite.")
            except (TypeError, ValueError) as error:
                raise ValueError(f"CSV line {reader.line_num}: {error}") from error
            samples.append(Sample(time, throttle, altitude))
    if not samples:
        raise ValueError("Input CSV contains no samples.")
    return samples


def replay(drone, samples):
    altitude = drone.initial_altitude_m
    velocity = drone.initial_velocity_m_s
    if altitude == 0:
        velocity = max(0.0, velocity)
    previous = samples[0]
    for sample in samples:
        elapsed = sample.time_s - previous.time_s
        # Hold the previous command between timestamps. Small steps resolve ground contact.
        steps = max(1, math.ceil(elapsed / 0.01))
        dt = elapsed / steps
        acceleration = previous.throttle * drone.max_thrust_n / drone.mass_kg - drone.gravity_m_s2
        for _ in range(steps):
            altitude += (velocity + 0.5 * acceleration * dt) * dt
            velocity += acceleration * dt
            if altitude <= 0:
                altitude = 0.0
                velocity = max(0.0, velocity)
        yield altitude, velocity
        previous = sample


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--input", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    try:
        if args.output.resolve() in {args.input.resolve(), args.config.resolve()}:
            raise ValueError("Choose an output path distinct from the input and configuration.")
        drone = Drone(**json.loads(args.config.read_text(encoding="utf-8-sig")))
        samples = read_samples(args.input)
        errors = []
        with args.output.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow([
                "time_s", "throttle", "predicted_altitude_m", "predicted_velocity_m_s",
                "measured_altitude_m", "altitude_error_m",
            ])
            for sample, (altitude, velocity) in zip(samples, replay(drone, samples)):
                measured = sample.measured_altitude_m
                error = None if measured is None else altitude - measured
                if error is not None:
                    errors.append(error)
                writer.writerow([sample.time_s, sample.throttle, altitude, velocity, measured, error])
    except (OSError, TypeError, ValueError) as error:
        parser.error(str(error))

    print(f"Wrote {len(samples)} predictions to {args.output}")
    if errors:
        rmse = math.sqrt(sum(error ** 2 for error in errors) / len(errors))
        print(f"Altitude RMSE: {rmse:.4f} m over {len(errors)} measurements")


if __name__ == "__main__":
    main()
