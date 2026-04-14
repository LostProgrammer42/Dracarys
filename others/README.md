# Others — README

This folder contains supplementary documentation, photographs, simulation files, and testing results that support the main PCB and assembly documentation. Below is a guide to every file and subfolder present.

---

## Folder Structure

```
Others/
├── PCB_Soldering.jpeg
├── Assembly_four_links.jpeg
├── Assembly_two_links_Setup.jpeg
├── Perfboard_Header_Pins.jpeg
├── PCB.jpeg
├── PCB_Zoomed.jpeg
├── PCB Testing/
├── PCB Simulation/
├── problems, reflections, future work/
└── simulation/
├── User_Manual.pdf

```

---

## Image Files

### `PCB.jpeg`
A photograph of the fabricated PCB. Provides a full view of the board, showing the overall layout, component placement, and connector positions.

### `PCB_Zoomed.jpeg`
A close-up photograph of the PCB, allowing finer details such as trace routing, solder joints, component markings, and pad quality to be inspected.

### `PCB_Soldering.jpeg`
A photograph documenting the soldering work done on the PCB. Useful for quality inspection of solder joints and as a reference for rework or repair.

### `Perfboard_Header_Pins.jpeg`
A photograph of the perfboard with header pins populated. This shows the physical interface between the perfboard (housing the ESP, BNO, and Ultrasonic sensor) and the rest of the electronics — refer to the CAD README for context on perfboard placement in the assembly.

### `Assembly_two_links_Setup.jpeg`
A photograph of the drone in a two-link configuration. Documents an intermediate assembly stage, useful for understanding the build-up sequence and verifying joint and gimbal positioning at that stage.

### `Assembly_four_links.jpeg`
A photograph of the fully assembled four-link drone configuration. This represents the complete mechanical assembly and serves as a reference for the final build state.

### `User_Manual.pdf`
A user manual that provides the entire procedure on how to operate the drone from scratch.

---

## Subfolders

### `PCB Testing/`
Contains the results of physical PCB testing performed using the Keithley power supply, a 2.2 Ω power resistor, and a multimeter. The primary test documented here is **line regulation** — measuring output voltage stability across an input range of 9.5 V to 12 V. Refer to `README.md` in this subfolder for full methodology and results.

### `PCB Simulation/`
Contains the WeBench simulation files and photographs used to design and verify the power IC component values before PCB fabrication. This includes the simulated schematic, transient response, and steady-state response. Refer to `README.md` in this subfolder for full details.

### `simulation/`
Contains simulation files related to the broader system — likely flight dynamics, control loop, or mechanical behaviour simulations. Refer to the relevant simulation README within this subfolder for details.

### `problems, reflections, future work/`
Contains notes, observations, and lessons learned during the project. This subfolder documents:
- Problems encountered during design, fabrication, or assembly.
- Reflections on design decisions and what could have been done differently.
- Proposed future work and improvements for subsequent iterations of the drone.

This is a valuable reference for anyone continuing development on this project.

---

## References

- CAD README — for mechanical assembly context relating to the perfboard and PCB placement.
- PCB Testing README — 
- WeBench Simulation README — 
- Firmware/Code README — for sensor wiring and pin assignments visible in the perfboard photographs.
