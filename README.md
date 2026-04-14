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

The repository is organized into five main functional areas: source code, PCB design, mechanical models, milestone reports, and supporting documentation.

---

### `/src` — Source Code
This folder contains all software written for the project, split into two subfolders for the embedded and control layers.

#### `/src/ESP32S3` — Embedded Firmware
Contains the MicroPython firmware for the link-level ESP32-S3 modules.
* **`ESP32_Test.py`** — Initial hardware validation script.
* **`ESP_Code_Faster_TCP.py`** — Dual-core implementation using TCP communication.
* **`ESP_Code_Faster_UDP.py`** — Optimized dual-core version using UDP for low-latency control (used in flight tests).
* **`README.md`** — Documents pinouts, wiring, and flashing instructions.

#### `/src/Laptop_Controller` — Flight Controller
Contains the master Python controller that runs on the ground station.
* **`controller_code.py`** — The primary control script.
* **`README.md`** — Documents the control architecture, including cascaded PID, $SO(3)$ error formulation, and wrench matrix allocation.

---

### `/pcb` — PCB Design
Contains the KiCad project files and manufacturing exports for the custom "Dracarys" link boards.
* **`/Dracarys_PCB`** — The core KiCad project directory (layout and schematics).
* **`/KICAD_Libraries`** — Custom component footprints and symbols.
* **`/extras`** — High-resolution renders including **`PCB_3D_View.png`**, **`PCB_BCu.png`** (Bottom Copper), and **`PCB_FCu_BW.png`** (Front Copper).
* **`README.md`** — Technical specs for the board.

---

### `/3d_models` — Mechanical Components
Organized by functional assembly, containing CAD files and visualization renders.
* **`/Gimbal`** — Subfolders for the `Gear_Mount`, `Battery_Mount`, `Body`, and `Motor_Mount`. Includes the full **`Gimbal_Assembly.step`**.
* **`/Joint`** — Components for the inter-link shape-transformation mechanism, including gears and servo mounts.
* **`/Landing_Leg`** — Structural parts for takeoff/landing stability.

---

### `/reports` — Milestone Documentation
Contains the formal PDF deliverables submitted throughout the development cycle.
* **`S-01-TUE-02-M0.pdf`** through **`S-01-TUE-02-M4.pdf`** — These cover the progression from initial design and BOM to the final flight performance and project reflections.

---

### `/others` — Documentation & Build Media
This folder serves as the central archive for testing data, photographs, and the user manual.

#### Subdirectories:
* **`/PCB Simulation`** & **`/PCB Testing`** — Validation logs for the custom electronics.
* **`/problems, reflections, future work`** — Internal notes on technical challenges and future iterations.
* **`/simulation`** — Dynamic and kinematic modeling data.

#### Key Files:
* **`User_Manual.pdf`** — The complete guide for system operation.
* **Build Photographs** — Includes **`PCB_Soldering.jpeg`**, **`PCB_Zoomed.jpeg`**, and **`Assembly_four_links.jpeg`** documenting the hardware evolution.
* **`README.md`** — A detailed index for all supporting files.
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
