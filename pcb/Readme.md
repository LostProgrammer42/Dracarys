# DRACARYS — Power Distribution & Servo Voltage Regulator PCB

![3D View](PCB_3D_View.png)

## Overview

**DRACARYS** is a 2-layer power distribution board (PDB). Its primary function is to:

1. Distribute raw 3S LiPo battery voltage (11.1V) directly to ESCs via XT60 connectors.
2. Step down 11.1V to **6.4V** using a switching buck regulator to power up to **4 MG995 servo motors**.

The PCB was designed with a focus on high-current power routing, using copper planes instead of narrow traces wherever significant current flows.

---

## Specifications

| Parameter | Value |
|---|---|
| Input Voltage | 11.1V (3S LiPo) |
| Output Voltage (Servo Rail) | 6.4V |
| Max Output Current (Regulator) | 4A |
| Servo Support | Up to 4× MG995 (1A each @ full torque) |
| Battery Connector | XT60 (J1) |
| ESC Connectors | XT60 (J2, J3) |
| Servo Connector | JST / through-hole header (J1 servo) |
| PCB Layers | 2 (Top: F.Cu, Bottom: B.Cu) |
| Board Dimensions | ~80 × 65 mm |
| Mounting Holes | 4× (one at each corner) |

---

## Block Diagram

```
[3S LiPo Battery]
       |
       | 11.1V (via XT60 J1)
       |
  _____|_______________________
  |                           |
  | (Direct)                  | (Via TPS565242 Buck Converter)
  |                           |
[ESC 1 - XT60 J2]      [6.4V Rail]
[ESC 2 - XT60 J3]           |
                        [Servo 1–4]
                        (MG995, up to 1A each)
```

---

## PCB Layout Description

The board is divided into **two functional sections**:

### Lower Section — Battery & ESC Power Distribution
- Houses the battery input XT60 connector (J1) and two ESC output XT60 connectors (J2, J3).
- The battery voltage is routed **directly** to the ESCs using **wide copper planes** (no narrow signal traces) to minimize resistance and handle the high currents involved.
- Power plane trace width: **2.5 mm** for high-current paths; **0.5 mm** for general routing; **0.2 mm** where space was constrained.

### Upper Section — Buck Converter (Switching Regulator)
- Contains the TPS565242 switching regulator and all associated passive components.
- The output 6.4V is routed to the servo connector.

---

## Key Components

### U1 — TPS565242 Switching Buck Regulator (Texas Instruments)
- Package: **SOT-563**.
- Switching frequency and compensation network selected per **TI WEBENCH / simulation tool** recommendations.
- High-current pins (SW node and V_IN) are connected via **dedicated copper planes** rather than routed tracks.

> **Design Decision:** A breakout board approach was initially considered for the SOT-563 package, but was rejected due to risks of added parasitic inductance and capacitance between the IC and its decoupling/bootstrap components, which could cause voltage instability or switching noise. The board was therefore sent for external PCB fabrication.

### L1 — Power Inductor
- Rated for up to **12A** (TI simulation recommended).
- Size required a **custom footprint** (present in subfolder `KICAD_Libraries\Custom_Inductor`), created manually from the component datasheet.
- Routed using a copper plane due to the high switching currents passing through it.

### Decoupling Capacitors
- Values recommended by TI simulation were used wherever available.
- In cases where exact capacitor values were unavailable, **parallel combinations** of available SMD capacitors were used to achieve the required capacitance.
- Footprints selected based on standard SMD capacitors available in the lab.

---

## Copper Pour & Plane Strategy

| Layer | Color (KiCad) | Usage |
|---|---|---|
| F.Cu (Top) | Red | Signal routing, IC power planes, converter section planes |
| B.Cu (Bottom) | Blue | Ground planes, via stitching, power transfer planes |

### Power Transfer (Battery → Converter)
Since the battery connectors are in the lower section and the converter IC is in the upper section, current is transferred between them as follows:

1. A **2.5 mm wide track** exits the battery connector plane on the bottom layer.
2. It connects to a **large copper plane** on the bottom layer.
3. A mirrored copper plane sits on the **top layer**, connected to the bottom plane through **via stitching**.
4. The top-layer plane is directly connected to the **V_IN pad of U1 (TPS565242)**.

### Parasitic Capacitance Mitigation
In one region where the top-layer ground plane overlaps with the bottom-layer power plane, a parasitic capacitance would be formed between the two. To reduce this, the bottom-layer power plane in that region was poured as a **hatched (grid) pattern** instead of a solid fill, reducing the effective overlapping copper area and thus the unwanted capacitance.

### Ground Planes
- All areas not occupied by power planes are filled with **ground copper pours** on both layers.
- Top and bottom ground planes are connected together via **via stitching** throughout the board.

---

## PCB Views

### 3D View
![3D View](PCB_3D_View.png)

### Front Copper (F.Cu)
![Front Copper](PCB_FCu_BW.png)

### Back Copper (B.Cu)
![Back Copper](PCB_BCu.png)

---

## Connector Pinout

### J1 — Battery Input (XT60)
| Pin | Net |
|---|---|
| 1 | GND |
| 2 | V_BAT (11.1V) |

### J2, J3 — ESC Output (XT60)
| Pin | Net |
|---|---|
| 1 | GND |
| 2 | V_BAT (11.1V, direct from battery) |

### Servo Power Connector
| Pin | Net |
|---|---|
| 1 | V_SERVO (6.4V) |
| 2 | GND |

---

## Design Notes & Decisions

- **Why external fabrication?** The SOT-563 package pitch is too fine for the in-house PCB lab at IIT Bombay. The board was intentionally designed for external manufacture to keep the layout clean and standardized for potential reuse.
- **Why planes over tracks?** At currents up to 4A (regulator) and higher (battery-to-ESC), standard signal-width traces would have unacceptable resistance and thermal dissipation. Copper planes distribute current evenly and reduce impedance.
- **Inductor custom footprint:** No off-the-shelf KiCad footprint matched the chosen 12A inductor's physical dimensions, so a custom footprint was created from the component datasheet.
- **Mounting:** Four M3 mounting holes are provided at the corners of the board for chassis integration.

---

## Manufacturing

- **Layers:** 2
- **Min Track Width:** 0.2 mm (signal), 0.5 mm (general), 2.5 mm (high-current)
- **Surface Finish:** HASL
- **Solder Mask:** Both sides
- **Silkscreen:** Both sides

---
## Known Issues

### KI-001 — Inductor Footprint Overflow / Screw Terminal Collision
- **Issue:** The power inductor (L1) extends slightly beyond its footprint boundary, causing a physical collision with the adjacent screw terminal.
- **Workaround:** The screw terminal was installed from the bottom side of the board instead of the top, with one pin slightly bent to create clearance. The inductor was then soldered at a slight slant to fit within the available space.
- **Root Cause:** Footprint undersize relative to the actual component body dimensions.
- **Planned Fix:** Move the screw terminal slightly downward on the PCB in the next revision to provide adequate clearance for the inductor.
---