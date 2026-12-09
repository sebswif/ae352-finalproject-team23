# ae352-finalproject-team23

## Six-degree-of-freedom quadrotor

The Python model implements the draft's 3-2-1 Euler kinematics, X-frame rotor hub velocities, rigid-body force and moment equations, BEMT thrust and shaft torque, motor voltage balance and spool-up, and battery discharge and cutoff.

### Read the code in simulation order

1. [Configuration](configs/quadrotor_example.json) defines the airframe, propellers, motors, and battery. [`load_model`](drone_twin/simulate.py) converts the inputs to SI units and builds the model.
2. [Propulsion](drone_twin/propulsion.py) computes rotor thrust and shaft torque from speed and local airflow. It also computes motor current, steady rotor speed, and battery discharge.
3. [Rigid-body dynamics](drone_twin/quadrotor.py) converts the Earth-frame state into local hub airflow, sums the rotor forces and moments, and advances the aircraft and battery in `Quadrotor.step`.
4. The flight scenarios provide the four motor commands. [Hover](drone_twin/simulate.py) holds the analytical trim, [circular flight](drone_twin/circular_flight.py) tracks a moving reference, and the [two-leg mission](drone_twin/mission.py) generates a reference for each phase and follows it through touchdown.
5. [Plot generation](drone_twin/plot_results.py) runs the three scenarios and writes their figures. Each plotting module takes the scenario history and lays out its panels.

### Run the simulations

Run from the repository root with Python 3.10 or later.

```powershell
python -m drone_twin.simulate hover --config configs/quadrotor_example.json --output hover_predictions.csv
python -m drone_twin.simulate circle-trim --config configs/quadrotor_example.json
```

The hover run starts at the analytical trim state at 1 m and adjusts the common duty as the pack voltage falls. The default duration is 120 s. Use `--duration` to set a longer run for an endurance estimate, or `--dt` to refine the integration step. The CSV includes the flight state, motor speeds, pack voltage, current used in the preceding step, depth of discharge, and delivered energy. The circle command computes the steady wrench and individual rotor speeds for the draft's 2 m radius and 0.5 m/s speed using each rotor's local hub inflow.

For custom inputs, load the configuration with `drone_twin.simulate.load_model(Path(...))` and call `model.step(flight, battery, throttle, dt)` with four duties in [0, 1]. Rotor order is front-left, rear-left, rear-right, front-right. Spin signs viewed from above are CCW, CW, CCW, CW. Units are SI, angular speeds are in rad/s, and the body axes are forward-left-up. Battery cell OCV polynomial coefficients are ordered from constant term to highest power.

The final runs use zero fuselage drag and zero blade-profile drag ($C_{d0}=0$). Induced and axial-inflow power still produce shaft torque for yaw and electrical load. The BEMT model solves the positive-thrust branch and clips negative shaft load and motor current to zero. The ground filter clamps altitude and downward velocity. Hover starts at trim, while circular flight and the two-leg mission use position and attitude feedback.

The configuration uses the report's 0.9893 kg parts subtotal, 220 mm hub distance, 80 mm fuselage radius and 60 mm fuselage height. Each hub carries a 53 g motor and a 13 g propeller. The remaining 725.3 g goes into the cylinder term. The report's inertia equations give $I_{xx}=I_{yy}=0.00776687$ kg·m² and $I_{zz}=0.01509856$ kg·m². The two 30 mm blades and 127 mm rotor radius give solidity 0.1504. The propeller cap is 11.772 N (1.2 kgf). The motor model uses 935 rpm/V, 0.115 Ω and 0.0102 N·m/A, with an assumed 80 ms spool time and 95% ESC efficiency.

The battery model uses 7 mΩ, the midpoint of the table's 4–10 mΩ range. The 3S pack is rated at 11.1 V nominal and starts at 12.6 V in the configured full-charge OCV model. The 0.86 kgf motor thrust rating, 20 A continuous and 30 A peak ESC ratings, and 88 A pack discharge rating are hardware specifications. The simulation currently models voltage sag and low-voltage cutoff and assumes zero auxiliary load.

To regenerate all three PNGs in `plots/`, install NumPy and Matplotlib and run:

```powershell
python -m drone_twin.plot_results
```

To regenerate a single figure, run the corresponding module:

```powershell
python -m drone_twin.plot_hover_3d
python -m drone_twin.plot_circular_flight
python -m drone_twin.plot_mission
```

## Two-leg flight mission

Run `python -m drone_twin.plot_mission` to regenerate `plots/flight_mission.png`. The figure compares the commanded trajectory with the flight simulated using `configs/quadrotor_example.json`, including the rotor, motor, battery, and rigid-body equations. The descent panel shows the 1 cm/s limit.

### Values for the report

Use the inertia values above and set $C_{d0}=0$ in the report equations. The hover coefficients are $C_T=0.01088045$ and $C_P=0.00092290$. Each rotor produces 2.426 N and requires 26.14 mN·m at 667.44 rad/s (6,374 rpm). The initial hover duty is 0.5644. The analytical circle requires 9.70582 N total thrust and a −0.730° bank. Each run starts from a full battery.

| Run | Duration (s) | Mean pack power (W) | Energy (kJ) | Final pack voltage (V) |
| --- | ---: | ---: | ---: | ---: |
| Hover | 120.00 | 76.72 | 9.207 | 12.240 |
| Circle | 60.00 | 76.61 | 4.597 | 12.400 |
| Two-leg mission | 136.76 | 77.29 | 10.570 | 12.19 |

Each 5 s leg advances 4.992 m, equivalent to 0.9985 m/s based on net displacement. Integrating the magnitude of horizontal velocity gives 1.022 m/s mean ground speed because the vehicle briefly reverses as it settles. The mission starts descent at 24 s and touches down at (5, 5, 0) m with a peak descent rate of 0.926 cm/s. The longer hover run reaches the 9.9 V cutoff at 908.7 s with the configured battery model. These figures are for nominal initial conditions.

### Single-charge test

Run `python -m drone_twin.battery_run` from the repository root to run hover, circular flight, and the two-leg mission on one simulated battery charge. Each goal starts from its prescribed flight state and inherits the preceding goal's battery state. Flight transitions between goals are outside the simulation.

The three goals take 316.76 s and use 24.373 kJ (6.770 Wh). The pack voltage at the end of hover, circle, and mission is 12.240 V, 12.078 V, and 11.698 V, respectively. The minimum voltage is 11.698 V, above the 9.90 V cutoff. Final depth of discharge is 31.7%.

## Altitude-only CSV replay

This Python model predicts altitude and vertical velocity from collective throttle. It assumes level flight, thrust proportional to normalized throttle, and a flat ground plane at zero altitude. The example uses synthetic commands and illustrative vehicle parameters.

From the repository root, run with Python 3.10 or later:

```powershell
python -m drone_twin --config configs/example.json --input scenarios/takeoff_landing.csv --output takeoff_landing_predictions.csv
```

For flight replay, use a CSV with strictly increasing `time_s` and normalized `throttle` from 0 to 1. Each command is held until the next timestamp. Add a `measured_altitude_m` column to compare measurements with predictions. Missing measurements can be left blank. The output includes signed altitude errors (predicted minus measured), and the command prints altitude RMSE for available measurements.

For your aircraft, set the measured mass, estimate maximum collective thrust, and set the optional `initial_altitude_m` and `initial_velocity_m_s` to match the start of the log. Use altitude relative to the ground plane. If the log records PWM or individual motor commands, convert those readings to a collective input with an appropriate thrust calibration before replay.
