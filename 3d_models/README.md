# CAD Folder — README

This document describes the purpose and assembly instructions for all 3D-printed components organised under the CAD folder. The folder is divided into three top-level modules: **Gimbal**, **Joint**, and **Landing Leg**.

---

## Folder Structure

```
CAD/
├── Gimbal/
│   ├── Gear_Mount/
│   ├── Gimbal_Battery_Mount/
│   ├── Gimbal_Body/
│   ├── Gimbal_Gears/
│   └── Motor_Mount/
├── Joint/
│   ├── Joint_Module/
│   ├── Joint_Gears/
│   └── Servo_Mount/
└── Landing_Leg/
```

---

## Module 1 — Gimbal

The Gimbal module is the core structural and actuation assembly of the drone. It houses the servo motors, rotors, ESCs, battery, and the gearing system that controls pitch and roll.

---

### 1.1 Gear_Mount

**Purpose**

The Gear_Mount serves a dual purpose:

- It attaches to gears that are fixed onto the carbon fibre rod, providing a firm grip by allowing the diameter of the mount to be adjusted manually via screws.
- It prevents the carbon fibre rods from slipping out of the gimbals and joints. For joints, the mounts clamp tightly around the rod; for gimbals, they are placed on both sides of the gimbal, constraining axial movement along the rod.

**Assembly**

Gear_Mounts are always used in pairs.

1. Each mount has **2× M1 holes** — use M1 screws here to secure the mount to a host object (e.g., gear or servo mount body).
2. Each mount also has **2× M2 holes** — align a pair of mounts face-to-face and insert M2 screws through both.
3. Tighten the M2 screws progressively. As they tighten, the central hole diameter reduces, increasing friction against the carbon fibre rod and locking the assembly in place.

> ⚠️ Always tighten M2 screws gradually and evenly to avoid cracking the mount or deforming the rod interface.

---

### 1.2 Gimbal_Battery_Mount

**Purpose**

The battery mount securely attaches the battery to the circular carbon fibre rod while intentionally remaining loose on the rod so the battery always hangs **vertically downward**. This pushes the Centre of Mass (COM) to the lowest possible point — critical for passive stability. The design also allows the battery to be removed quickly for charging or replacement.

**Assembly**

Battery mounts are always used in pairs.

1. Slide the **first battery mount** onto the long carbon fibre rod after inserting the first gimbal leg.
2. Slide the **second battery mount** onto the rod before inserting the second gimbal leg. This ensures the mounts sit directly below the gimbal module.
3. The mounts have a **bottom extension** — use zip ties through this extension to secure the battery firmly.
4. Confirm the battery hangs freely and swings vertical under gravity before final assembly.

> 📌 Do not over-tighten the mounts against the rod — the free rotation is intentional and essential for COM behaviour.

---

### 1.3 Gimbal_Body

**Purpose**

The Gimbal Body is the primary structural housing. It holds and rigidly secures:
- 2× servo motors
- 2× carbon fibre rods (one longer bottom rod, one shorter top rod)
- 2× rotor mounts
- 2× ESCs
- 2× rotors (BLDC motors)

It is designed to withstand in-flight vibrations without any internal component movement.

**Assembly**

The Gimbal Body has **4 circular holes of 3 cm diameter** — 2 at the bottom (aligned in one axis) and 2 at the top (aligned in the perpendicular axis).

1. Insert the **2 servo motors** into their designated recesses and screw them tightly in place.
2. Slide the **longer carbon fibre rod** into the first bottom hole.
3. Before sliding it fully through, thread on **both battery mounts** (see §1.2).
4. Push the rod all the way through and seat it in the second bottom hole.
5. Mount the **pitch and roll gears** onto this bottom rod and align them with their respective servo motors.
6. Insert the **shorter carbon fibre rod** into the 2 top holes.
7. Mount the **2 rotor-side gears** and the **2 motor mounts** onto this top rod.

---

### 1.4 Gimbal_Gears

**Purpose**

There are **4 gears** in total:

| Part Name | Attached To | Controls |
|---|---|---|
| `Gimbal_Pitch_CF_Gear` | Carbon fibre rod | Pitch axis |
| `Gimbal_Pitch_Servo_Gear` | Servo motor | Pitch axis |
| `Gimbal_Roll_CF_Gear` | Carbon fibre rod | Roll axis |
| `Gimbal_Roll_Servo_Gear` | Servo motor | Roll axis |

Together these gear pairs translate servo motor rotation into precise angular control of the rotor plane, which is fundamental to the drone's stability and manoeuvrability.

**Assembly — CF Gears (Gimbal_Pitch_CF_Gear & Gimbal_Roll_CF_Gear)**

1. Align the gear with the carbon fibre rod position.
2. Attach a **Gear_Mount pair** to the gear using the **4× M1 holes** and M1 screws (see §1.1 for Gear_Mount assembly).
3. Slide the carbon fibre rod through the central hole of the gear.
4. Tighten the **end rings** of the gear onto the rod to lock it axially.
5. Tighten the Gear_Mount M2 screws to eliminate rotational slip.

**Assembly — Servo Gears (Gimbal_Pitch_Servo_Gear & Gimbal_Roll_Servo_Gear)**

1. Locate the **servo horns** from the separate zipped packet that came with the servo motors.
2. Attach the servo horn to the gear through the **central hole** using self-tapping screws.
3. Mount the horn-gear assembly onto the servo motor shaft using the dedicated servo screw provided with the servo.

> ⚠️ Ensure the gear mesh between CF gears and servo gears is snug but not binding before tightening fasteners.

---

### 1.5 Motor_Mount

**Purpose**

The Motor Mount attaches the BLDC rotor motors to the smaller (top) carbon fibre rod. It is a safety-critical component — an in-flight detachment would allow the unguarded high-speed propellers to become a projectile hazard.

**Assembly**

1. Attach the **rotor base** to the BLDC rotor using **4 screws**.
2. Attach the **rotor base** to the **rotor mount body** using **4 more screws** in the slots at the top face. Apply **Loctite** to all these screws.
3. Slide the assembled rotor mount onto the smaller (top) carbon fibre rod via the hole at the bottom of the mount.
4. Apply **Feviquick (cyanoacrylate)** at the rod-hole interface and hold in position until cured.

> ⚠️ Loctite and Feviquick are mandatory on this assembly. Do not skip. Double-check rotor seating before any powered test.

---

## Module 2 — Joint

The Joint module connects two drone links and enables controlled angular shape-change between them through servo-actuated gearing.

---

### 2.1 Joint_Module

**Purpose**

The Joint Module is the central connector between two Servo_Mount assemblies. It allows the two mounts to rotate freely about it, and houses the joint gears so that servo gears can drive rotation precisely.

**Assembly**

1. Attach the **two Servo_Mounts** to the Joint Module using an **M6 screw** inserted from the top on each side.
2. Insert the **joint gears** into the recesses within the module.
3. Pass the **bottom screw** through the module hole and through the central hole of each gear.
4. Secure the top M6 screw with an **M6 nut** and tighten.

---

### 2.2 Joint_Gears

**Purpose**

There are **2 joint gears**:

| Part Name | Connected To | Role |
|---|---|---|
| `Joint_Gear_Special` | Joint Module | Fixed reference point — enables angle control |
| `Joint_Gear` | Servo motor | Driven gear — produces shape change |

These gears enable precise angle control between the two drone links, making **active shape change** possible.

**Assembly — Joint_Gear_Special**

1. Align the gear with the Joint Module connector.
2. Insert an **M1 screw** between the gear and the connector to fix rotation.
3. Insert an **M6 screw** through the central hole — this fixes the positional reference of the gear.
4. Tighten the M1 screw firmly. The M6 screw constrains position; the M1 screw constrains rotation.

**Assembly — Joint_Gear**

1. Attach using servo horns (from the servo's zipped packet), identical to the method described for Gimbal Servo Gears (§1.4).

---

### 2.3 Servo_Mount

**Purpose**

The Servo Mount houses the servo motor, the joint gear, and one carbon fibre rod. A Gear_Mount is also integrated here to secure the carbon fibre rod firmly.

**Assembly**

1. Attach the **servo motor** to the mount using **M2 screws**.
2. Attach the **gear** onto the servo motor shaft.
3. Attach the **2 Gear_Mounts** to the servo mount body (see §1.1).
4. Slide the **carbon fibre rod** into the mount and push it fully toward the joint end.
5. Tighten the Gear_Mount M2 screws to lock the rod.

---

## Module 3 — Landing_Leg

### 3.1 Landing_Leg

**Purpose**

The landing legs absorb impact energy during landing or an emergency drop. By distributing the impact load, they prevent it from reaching the battery — avoiding the risk of battery deformation or thermal runaway (bursting).

**Assembly**

1. Each landing leg has a **central hole** — slide the carbon fibre rod through it.
2. Fit **one leg on each side of the gimbal**, positioned as close to the gimbal body as possible.
3. Leaving the legs close to the gimbal ensures sufficient space remains outboard for the **perfboard and electronics**.

---

## Module 4 — Electrical Assembly

**Purpose**

The electrical subsystem integrates the flight controller, sensors, ESCs, and power system. Refer to the **Firmware/Code README** for sensor roles and the **PCB README** for wire harness and perfboard details.

**Assembly**

1. **Perfboard Population**
   - Mount the **ESP** (microcontroller), **BNO** (IMU), and **Ultrasonic sensor** on the perfboard.
   - Note orientation carefully for each component before soldering.

2. **Wiring**
   - Connect servo jumper wires and ESP jumper wires according to the pin mapping in the firmware code.
   - Double-check jumper orientation before powering on.

3. **ESC Mounting**
   - Attach the ESCs to the smaller (top) carbon fibre rod.
   - Connect each ESC's 3-phase output wires to the corresponding BLDC rotor.

4. **Propeller Installation**
   Follow all four rules below without exception:

   | Rule | Requirement |
   |---|---|
   | Thrust direction | Air must be pushed **downward** |
   | Propeller orientation | **Shiny side faces upward** |
   | Blade geometry | **Pointed (leading) edge forward** — trailing edge to the rear |
   | Rotation pairing | **Diagonally opposite propellers rotate in the same direction** |

> ⚠️ Incorrect propeller orientation is a common and dangerous mistake. Verify all 4 rules visually before any spin test.

---

## General Notes

- All M-series screw sizes mentioned (M1, M2, M6) refer to metric thread designations.
- Apply Loctite to all structural fasteners that are exposed to vibration.
- Use Feviquick sparingly and only where specified — excess adhesive can seize sliding joints.
- Always assemble in the order described; several steps require components to be threaded onto rods before they are fully seated.
- Refer to the Code README and PCB README for firmware pin assignments and PCB layout details respectively.
