<!-- Do Not Change the below line. It will affect your workflow badge -->
[![Review Assignment Due Date](https://classroom.github.com/assets/deadline-readme-button-22041afd0340ce965d47ae6ef1cefeee28c7c493a6346c4f15d667ab976d596c.svg)](https://classroom.github.com/a/9lqHKop1)

![Docs Added](https://github.com/edl-iitb/edl-26-project-submission-edl26_tue02/actions/workflows/classroom.yml/badge.svg)

<!-- ADD YOUR CHANGES AFTER THIS LINE -->

# DRACARYS — Dragon Drone

**Team TUE-02 | EE344: Electronic Design Lab 2026 | IIT Bombay**

| Name | Roll Number |
|------|-------------|
| Dev Arora | 23B1271 |
| Manan Garg | 23B1252 |
| Saniya Khinvasara | 23B1268 |
| Shivam Chaubey | 23B1244 |
| Stavan Mehta | 23B1259 |

---

## Project Abstract

DRACARYS is a transformable multi-link drone inspired by the DRAGON (Dual-Rotor embedded multilink Robot with the Ability of multi-deGree-of-freedom aerial transformatiON) platform. The drone is built as a chain of two rigid links, each carrying a pair of brushless motors mounted on a tilting gimbal. The inter-link joint is driven by servo motors, enabling the drone to morph its shape mid-air — transitioning between a bent (quadrotor-like) configuration and a linear (elongated) configuration — while maintaining stable flight through a custom-built flight controller running on a laptop.

Unlike conventional fixed-geometry drones, this platform can adapt its physical footprint to navigate through constrained or narrow environments. The full flight controller — including a cascaded PID attitude controller, an SO(3) orientation error formulation, and a convex wrench allocator — was developed entirely from scratch without using any commercial autopilot. The total hardware cost for the two-link prototype was kept under ₹17,000, making it a significantly more frugal implementation than the original research platform.

---

## Deliverables in This Repository

- **Custom flight controller** (laptop-side Python): cascaded PID + convex wrench allocator
- **ESP32-S3 firmware** (MicroPython): three versions tracking the evolution from single-core TCP to dual-core UDP
- **Custom PCB design** for each link board (fabricated externally via PCBPower)
- **3D-printed mechanical components**: gimbal mounts, joint connectors, landing legs, end rings
- **Bill of Materials** (BOM)
- **Milestone reports and presentations**
- **Wiring diagrams and prototype photographs**
- **Reflection document** covering technical and team learnings, and future work, across the 12-week course

---

## Repository Structure

The repository is organised into five main areas: source code, PCB design, mechanical models, reports, and supporting media. A `REFLECTIONS.md` at the root covers learnings and future work, and `bom.xlsx` contains the complete Bill of Materials with component names, suppliers, quantities, and unit costs.

### `/src` — Source Code

This folder contains all software written for the project, split into two subfolders.

#### `/src/ESP32` — Embedded Firmware

Contains three versions of the MicroPython firmware that ran on each link's ESP32-S3, representing the evolution of the communication architecture across the course. A `README.md` inside this folder documents the platform details, pin assignments, wiring diagram, and step-by-step flashing instructions.

- **`ESP32_Final_Code.py`** — v1: single-core TCP. The original firmware; sensor reads and network communication ran sequentially on one core, resulting in an effective control loop rate of ~5 Hz.
- **`ESP_Code_Faster_TCP.py`** — v2: dual-core TCP. Sensor reads were moved to Core-1 and networking to Core-0, improving responsiveness while still using TCP.
- **`ESP_Code_Faster_UDP.py`** — v3: dual-core UDP. Replaced TCP with UDP, eliminating connection-state overhead and achieving the target ~50 Hz control loop. This is the version used in all flight tests.

#### `/src/Laptop_Controller` — Flight Controller

Contains the laptop-side Python master controller. A `README.md` inside documents the full control algorithm (cascaded PID, SO(3) error formulation, wrench matrix allocation), all tunable parameters, the UI controls, and instructions for running the script.

- **`controller_code.py`** — The main controller script, most recent version used during flight testing.

---

### `/pcb` — PCB Design

Contains KiCad design files for the custom link boards, under `/pcb/PCB1`. Each link carries an ESP32-S3, a BNO055 IMU, ESC signal connectors, servo headers, and a 5V power regulation circuit. The folder contains:

- **`design.kicad_pcb`** — Full board layout, including component placement (with IMU located away from the ESP32 antenna keep-out zone), power planes, and connector footprints.
- **`schematic.sch`** — Circuit schematic for the link board.
- **`/pictures`** — Layer screenshots (copper, silkscreen, drill plan) and photographs of the fabricated and assembled boards.

---

### `/3d_models` — Mechanical Components

Contains STL files for all 3D-printed parts used in the build. All parts were printed in PLA on lab printers.

- **`/gimbal_mount`** — The tilting mount that holds the dual-motor assembly on each link and interfaces with the gimbal servo shaft.
- **`/joint_connector`** — The inter-link joint housing, which accommodates the servo driving shape transformation between adjacent links.
- **`/landing_leg`** — Legs attached to the outermost links to provide ground stability during takeoff and landing.
- **`/end_ring`** — End caps at the extremities of each link, providing structural closure and a routing path for motor and ESC wires.

---

### `/reports` — Milestone Reports and Presentations

Contains the formal deliverables submitted across the course.

- **`milestone_1.pdf`** — System design, component selection, and initial BOM.
- **`milestone_2.pdf`** — Hardware build status, PCB design, and firmware v1.
- **`milestone_3.pdf`** — Control algorithm implementation and flight test results.
- **`final_presentation.pdf`** — Full project summary presented at the end of the course.

---

### `/others` — Wiring Diagrams and Photographs

Contains supporting documentation and build media. A `README.md` inside serves as an index.

- **`wiring_diagram.pdf`** — Full system wiring covering power distribution, ESC connections, servo wiring, and IMU and ESP32 interconnects for each link.
- **`/photos`** — Prototype photographs across all build stages: the initial perfboard version, the PCB version, test rig setups (roll rig, two-rod rig, one-rod rig), and flight test sessions.

---

## Project Status Summary

| Objective | Status | Notes |
|-----------|--------|-------|
| Hardware design for shape-changing | ✅ Complete | All components validated |
| Custom flight controller | ✅ Complete | Built from scratch, no commercial autopilot |
| Shape transformation | ✅ Complete | Demonstrated up to ~60° joint angle |
| Stable flight | ⚠️ Partial | Control gains require further tuning |
| Frugal implementation | ✅ Complete | Total cost under ₹17,000 for 2 links |
| Safe testing protocols | ✅ Complete | Custom test rigs developed across all phases |

---

## Future Work

See `REFLECTIONS.md` for a detailed, technically grounded discussion of planned future extensions and incomplete deliverables.

A summary of the key directions:

- **Complete PID tuning for stable free flight** — the most immediate next step
- **Extend to four links** — the original design goal; the control algorithm already supports arbitrary link counts
- **Replace ultrasonic altitude sensor** — HC-SR04 is noisy on a tilting platform; BMP390 or VL53L1X are concrete replacements
- **Move computation on-board** — replace the laptop + WiFi architecture with a Raspberry Pi 5 or Jetson Nano
- **Structural hardening** — propeller guards and improved wire routing for reliable extended testing

---

## References

The following research papers formed the primary technical reference for this project. The control architecture, wrench matrix formulation, and gimbal design in DRACARYS are directly informed by this body of work.

1. **Zhao, M., Anzai, T., Shi, F., Chen, X., Okada, K., & Inaba, M.** — *Design, Modeling, and Control of an Aerial Robot DRAGON: A Dual-Rotor-Embedded Multilink Robot With the Ability of Multi-Degree-of-Freedom Aerial Transformation.* IEEE Robotics and Automation Letters.

2. **Zhao, M., Kawasaki, K., Okada, K., & Inaba, M.** (2016) — *Transformable multirotor with two-dimensional multilinks: modeling, control, and motion planning for aerial transformation.* Advanced Robotics, 30(13), 825–845. https://doi.org/10.1080/01691864.2016.1181006
