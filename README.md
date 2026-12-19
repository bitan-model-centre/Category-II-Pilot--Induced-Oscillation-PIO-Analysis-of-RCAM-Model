# RCAM Category II Pilot-Induced Oscillation (PIO) Analysis

A MATLAB/Simulink study analyzing **Category II (rate-limited) Pilot-Induced Oscillations (PIO)** on the 12-state nonlinear **Research Civil Aircraft Model (RCAM)**. The suite combines linearized stability analysis (Padé delay + actuator lag) with automated nonlinear time-domain sweeps across pilot gains, hydraulic rate limits, neuromuscular reaction delays, and operational disturbances.

## Overview

Modern aircraft rely on low-delay onboard autopilots and Stability Augmentation Systems (SAS), while human pilots introduce finite neuromuscular transport delay ($\tau_p \approx 0.15\text{–}0.35\text{ s}$). This project:
1. Trims and linearizes the RCAM model for steady, level cruise ($h = 1000\text{ m}$, $V = 80\text{ m/s}$).
2. Closes the onboard autopilot and SAS loops (pitch/altitude hold, PI autothrottle, roll/heading hold, yaw/sideslip dampers, and turn coordination $K_{ar}$).
3. Isolates the human neuromuscular delay strictly to the pilot's direct stick paths in `RCAM.slx`.
4. Compares analytical linear stability limits (`Kp_lin_roll`, `Kp_lin_pitch`) against 7 nonlinear simulation campaigns in `main.m`.

## Repository Structure

| File | Description |
| :--- | :--- |
| `main.m` | Runs all 7 nonlinear PIO analysis campaigns, extracts steady-state peak-to-peak metrics ($t \ge 20\text{ s}$), and generates Figures 1–3. |
| `rcam_trim.m` | Trims the aircraft using sequential Nelder–Mead (`fminsearch`), linearizes via central finite differences, closes autopilot loops, and computes `Kp_lin_roll` / `Kp_lin_pitch`. |
| `rcam.m` | Implements the 12-state nonlinear 6-DOF RCAM equations of motion (aerodynamics, propulsion, gravity, and kinematics). |
| `reference_commands.m` | Defines baseline flight conditions, doublet timings, wind flags, and engine failure parameters. |
| `gravity.m` | Computes local gravitational acceleration ($g_0$) using the WGS84 ellipsoidal Earth model. |
| `density.m` | Computes ambient air density ($\rho_0$) using the International Standard Atmosphere (ISA) troposphere model. |
| `geodetic_coord.m` | Handles geodetic coordinate transformations (latitude, longitude, altitude) relative to the Earth model. |
| `air_calc.m` | Computes aerodynamic air-data parameters (such as airspeed, angle of attack, sideslip, and dynamic pressure). |
| `RCAM.slx` | Nonlinear 12-state Simulink model with hydraulic actuators, rate limiters, Dryden turbulence forming filters, and isolated pilot transport delays. |

## Analysis Campaigns (`main.m`)

1. **Lateral (Aileron) Bifurcation Sweep:** $K_{p,\text{lat}} \in [0, 4.8]$ (step $0.4$) with a $5\text{ deg/s}$ roll doublet.
2. **Longitudinal (Elevator) Bifurcation Sweep:** $K_{p,\text{lon}} \in [0, 4.8]$ (step $0.4$) with a $5\text{ deg/s}$ pitch doublet.
3. **Aileron–Rudder Coupling:** Compares nominal turn coordination ($K_{ar}$) vs. disabled ($K_{ar} = 0$).
4. **Actuator Rate-Limit Sensitivity:** Tests $15$, $25$ (nominal), and $\infty\text{ deg/s}$ at $K_{p,\text{lat}} = 2.0$.
5. **Pilot Transport Delay Sensitivity:** Tests $\tau_p = 0.15$, $0.25$, and $0.35\text{ s}$ at $K_{p,\text{lat}} = 2.0$.
6. **Doublet Amplitude Trigger:** Tests $A_p = 2$, $5$, and $10\text{ deg/s}$ at $K_{p,\text{lat}} = 1.6$.
7. **Operational Disturbance Triggers:** Evaluates single-engine failure ($t = 5\text{ s}$) and Dryden turbulence + $5\text{ m/s}$ crosswind with no manual doublet ($A_p = A_q = 0$, $K_{p,\text{lat}} = 2.0$).

## Requirements

* MATLAB & Simulink (developed on R2026b)
* Control System Toolbox (`pidtune`, `margin`, `ss`)

## Quick Start

1. Clone this repository and open MATLAB in the project directory.
2. Run the full analysis suite:
   ```matlab
   main
