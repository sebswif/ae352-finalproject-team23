# ae352-finalproject-team23

## Six-degree-of-freedom quadrotor

The Python model implements the draft's 3-2-1 Euler kinematics, X-frame rotor hub velocities, rigid-body force and moment equations, BEMT thrust and shaft torque, motor voltage balance and spool-up, and battery discharge and cutoff.

Run from the repository root with Python 3.10 or later.

```powershell
python -m drone_twin.simulate hover --config configs/quadrotor_example.json --output hover_predictions.csv
python -m drone_twin.simulate circle-trim --config configs/quadrotor_example.json
```

The hover run starts at the analytical trim state at 1 m and adjusts the common duty as the pack voltage falls. The default duration is 120 s. Use `--duration` to set a longer run for an endurance estimate, or `--dt` to refine the integration step. The CSV includes the flight state, motor speeds, pack voltage, current used in the preceding step, depth of discharge, and delivered energy. The circle command computes the steady wrench and individual rotor speeds for the draft's 2 m radius and 0.5 m/s speed using each rotor's local hub inflow.

For custom inputs, load the configuration with `drone_twin.simulate.load_model(Path(...))` and call `model.step(flight, battery, throttle, dt)` with four duties in [0, 1]. Rotor order is front-left, rear-left, rear-right, front-right. Spin signs viewed from above are CCW, CW, CCW, CW. Units are SI, angular speeds are in rad/s, and the body axes are forward-left-up. Battery cell OCV polynomial coefficients are ordered from constant term to highest power.

The configuration is illustrative. Replace the motor, propeller, battery, and airframe parameters with team data before using results for hardware or endurance claims. Both models assume zero fuselage drag and frictionless ground contact. The ground filter clamps altitude and downward velocity. The BEMT model includes blade profile drag and retains the inflow terms in shaft torque for yaw and power. It solves the positive-thrust branch and clips negative shaft load and motor current to zero. Hover is an initialized trim check, and the circle output is a steady reference. Closed-loop disturbance rejection and the multi-segment mission are outside these runs.

The example configuration uses whole numbers in the units indicated by each key, including millimeters, millivolts, and percentages. The loader converts them to SI and also accepts the original SI keys. Use one unit format per parameter.

To regenerate the hover and circular-flight PNGs in `plots/`, install NumPy and Matplotlib and run:

```powershell
python -m drone_twin.plot_results
```

## Altitude-only CSV replay

This Python model predicts altitude and vertical velocity from collective throttle. It assumes level flight, thrust proportional to normalized throttle, and a flat ground plane at zero altitude. The example uses synthetic commands and illustrative vehicle parameters.

From the repository root, run with Python 3.10 or later:

```powershell
python -m drone_twin --config configs/example.json --input scenarios/takeoff_landing.csv --output takeoff_landing_predictions.csv
```

For flight replay, use a CSV with strictly increasing `time_s` and normalized `throttle` from 0 to 1. Each command is held until the next timestamp. Add a `measured_altitude_m` column to compare measurements with predictions. Missing measurements can be left blank. The output includes signed altitude errors (predicted minus measured), and the command prints altitude RMSE for available measurements.

For your aircraft, set the measured mass, estimate maximum collective thrust, and set the optional `initial_altitude_m` and `initial_velocity_m_s` to match the start of the log. Use altitude relative to the ground plane. If the log records PWM or individual motor commands, convert those readings to a collective input with an appropriate thrust calibration before replay.
