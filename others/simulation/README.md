# DRACARYS — Simulation / Proof-of-Concept

## Overview

This folder contains the real-time simulation and hardware-in-the-loop controller for **DRACARYS**, a 4-link morphing multirotor drone with 8 gimballed thrust motors. The simulation validates the full flight-control pipeline — from joystick input through control allocation to 6-DOF physics — before deployment on physical hardware.

## Contents

| File | Description |
|------|-------------|
| `source_code\laptop_controller.py` | Main controller script: runs the control loop, allocator, physics simulation, network I/O, and live matplotlib dashboard |
| `simulation_video.mov` | Screen recording of the simulation running in real time, demonstrating stable hover, altitude tracking, lateral manoeuvring, and quad ↔ linear morphing transitions |

## What the Simulation Does

The controller operates in two modes toggled by an on-screen button:

- **SIM mode** — full 6-DOF rigid-body physics are integrated at 100 Hz (`dt = 0.01 s`). Thrust noise, IMU measurement noise (0.3° per link), and per-motor bias offsets are injected to stress-test the controller under realistic disturbances.
- **HW mode** — the same control loop drives 4 Raspberry Pi Pico W boards over UDP/WiFi. IMU quaternions and ultrasonic altitude readings flow in; motor thrust, gimbal angle, and joint angle commands flow out. Physics integration is replaced by real sensor feedback.

Both modes share identical control law code, so any behaviour validated in simulation transfers directly to the hardware.

## Control Architecture

The controller implements the following pipeline every tick:

1. **Altitude PID** — a proportional–integral–derivative loop (`Kp=20, Ki=2, Kd=12`) regulates height using either simulated ground truth or a low-pass-filtered ultrasonic reading (α = 0.15).
2. **Lateral force input** — a virtual joystick (mouse or WASD) applies lateral force commands up to ±4 N per axis, passed through a deadzone (0.12) and quadratic scaling curve for fine control near centre.
3. **Attitude controller** — SO(3) geometric attitude tracking with angular-velocity damping (`K_R=10, k_ω=55`) computes the desired torque vector.
4. **Gimbal inverse kinematics** — each link's IMU rotation matrix (or simulated FK rotation) is used to solve for the roll/pitch gimbal angles that align the local thrust vector with the desired body-frame force direction, clamped to ±45°.
5. **Control allocation (CVXPY/OSQP)** — a quadratic-program allocator distributes the 6-DOF wrench command across 8 motors (normalised 0–1), respecting thrust bounds.
6. **Morphing state machine** — joint angles are interpolated over a 3-second trajectory between the quad configuration (each joint at 90° yaw, producing a square spiral footprint) and the linear configuration (all joints at 0°, fully extended).

## Physical Parameters

| Parameter | Value |
|-----------|-------|
| Link length | 0.45 m |
| Gimbal span | 0.18 m |
| Link mass | 0.9 kg |
| Total mass | 3.6 kg (4 links) |
| Max thrust per motor | 4.9 N |
| Max lateral force | 4.0 N |
| Inertia tensor | diag(2, 2, 2) kg·m² |
| Gimbal angle limit | ±45° |

## Relevance to the Design

The simulation validates several critical design decisions:

- **Morphing feasibility** — the quad ↔ linear transition completes in 3 seconds without loss of attitude stability, confirming that the joint trajectory and concurrent thrust reallocation work together smoothly.
- **Gimbal authority** — the ±45° gimbal range is sufficient to maintain full 6-DOF controllability across both configurations and during transitions. The dashboard colour-codes angles approaching saturation (green → gold → orange) to flag any marginal cases.
- **Allocation convergence** — the OSQP-based QP solver converges within the 10 ms control period for all tested manoeuvres, confirming real-time feasibility on laptop-class hardware (and by extension on the Pico W command loop).
- **Sensor noise tolerance** — injected IMU noise (0.3°/link) and motor bias offsets do not destabilise the controller, providing confidence that consumer-grade BNO055 IMUs and brushless motors will be adequate.
- **Hardware communication protocol** — the UDP packet format (JSON inbound at 256 B, binary struct outbound at 21 B) has been validated end-to-end in HW mode with mock Pico W firmware, confirming latency stays within one control period.
- **Altitude control** — the PID loop with low-pass-filtered ultrasonic feedback tracks setpoints between 0.3 m and 3.5 m with no steady-state error, validating the sensor fusion approach before integrating GPS or motion capture for XY.

## How to Run

```bash
pip install numpy scipy cvxpy matplotlib
python laptop_controller.py
```

The dashboard opens a matplotlib window with a 3D view, telemetry plots, gimbal angle readout, joystick pad, altitude slider, and morph controls. Use the mouse on the joystick circle or press WASD for lateral force input. The altitude slider sets the height target. Click the morph buttons to trigger shape transitions.

To enter hardware mode, set the four `PICO_IPS` addresses at the top of the file to your Pico W board IPs, then click the **⚡ SIM MODE** button to toggle to **⚡ HW MODE**. Network threads start automatically.

## Dependencies

- Python 3.9+
- NumPy, SciPy, CVXPY (with OSQP solver), Matplotlib
- For HW mode: 4× Raspberry Pi Pico W running the companion firmware, connected on the same WiFi network
