# Flight Controller Perfboard - Digital & Signal Routing Board

![Perfboard Top View](Perfboard_Image_1.jpeg)
![Perfboard Bottom View](Perfboard_Image_2.jpeg)

## Overview

This perfboard serves as the **digital and signal routing layer** of the drone, complementing the DRACARYS power distribution PCB. While the PDB handles raw power, this board manages all control signals, sensor communication, and regulated power distribution to the microcontroller and peripherals.

The board hosts an **ESP32-S3 Pico** as the flight controller, a **BNO055 IMU**, and connectors for servos, ESCs, and an ultrasonic sensor. All connections are made via point-to-point soldering on a standard perfboard with female pin headers for modularity.

---

## Board Components

| Component | Role |
|---|---|
| ESP32-S3 Pico | Main flight controller / MCU |
| BNO055 (IMU) | 9-DOF orientation sensing via I2C |
| Ultrasonic Sensor | Distance sensing (altitude) |
| 4× Servo Headers | Signal output to MG995 servos |
| 2× ESC Headers | PWM signal output to ESCs |
| Pin Headers | Modular connection for all sub-boards |

---

## Pin Assignments

### Servo Outputs

| Servo | ESP32-S3 GPIO |
|---|---|
| Servo 1 | GPIO 1 |
| Servo 2 | GPIO 6 |
| Servo 3 | GPIO 34 |
| Servo 4 | GPIO 38 |

### ESC Signal Outputs

| ESC | ESP32-S3 GPIO |
|---|---|
| ESC 1 | GPIO 4 |
| ESC 2 | GPIO 36 |

### BNO055 IMU (I2C)

| Signal | ESP32-S3 GPIO |
|---|---|
| SDA | GPIO 11 |
| SCL | GPIO 12 |
| VCC | 3.3V (from ESP32 3V3 pin) |
| GND | GND |

### Ultrasonic Sensor

| Signal | ESP32-S3 GPIO |
|---|---|
| Trig | GPIO 14 |
| Echo | GPIO 15 |
| VCC | 3.3V |
| GND | GND |

---

## Power Architecture

### ESP32-S3 Pico Power Supply

The ESP32-S3 Pico is powered via its **VSYS pin** from the BEC output of **ESC 1** (5V regulated).

> **Why VSYS and not VBUS?**
> The ESP32-S3 Pico has an internal diode between VBUS and VSYS. By powering through VSYS, both the USB-C port and the ESC BEC can be connected simultaneously without conflict. The diode prevents the USB host's 5V and the ESC BEC's 5V from fighting each other, allowing the board to be debugged over USB while it is also powered by the ESC - a common requirement during development and tuning.

### Servo Power Supply

Servos are powered directly from the **BEC outputs of the two ESCs**, not from the ESP32:

| ESC | Powers |
|---|---|
| ESC 1 BEC | Servo 1, Servo 2 (signal via GPIO 1, 6) |
| ESC 2 BEC | Servo 3, Servo 4 (signal via GPIO 34, 38) |

Each ESC's BEC is rated to supply sufficient current for 2× MG995 servos under typical operating loads.

---

## IMU Placement Notes

### Interference Avoidance
The BNO055 IMU was deliberately placed **away from the ceramic WiFi antenna** of the ESP32-S3 Pico. During initial testing, proximity to the antenna was found to cause interference that prevented stable WiFi connections. Moving the IMU to the opposite end of the perfboard resolved this.

### Axis Alignment
The BNO055 was oriented on the board so that its **X, Y, and Z axes are physically aligned with the intended drone body axes**. This eliminates the need for software axis remapping and ensures that the IMU output can be used directly for attitude estimation without coordinate transformation.

---

## Board Layout Description

The perfboard uses **female pin headers** soldered in place for all module connections, allowing the ESP32-S3 Pico and BNO055 breakout to be swapped out if needed.

The back of the board (Image 2) shows the soldering pattern — connections are made using **short jumper wires and solder bridges** between adjacent header pins, routed to avoid crossing high-frequency signal lines with power lines where possible.

---

## System Integration

This perfboard connects to the rest of the drone system as follows:

```
[DRACARYS PDB]
    |-- V_BAT (11.1V) --> ESC 1, ESC 2 (motor power)
    |-- V_SERVO (6.4V) --> Servos 1–4 (via PDB servo rail)
    |-- ESC 1 BEC (5V) --> Perfboard VSYS (ESP32 power)
    |-- ESC 1 BEC (5V) --> Servo 1, Servo 2 power
    |-- ESC 2 BEC (5V) --> Servo 3, Servo 4 power

[Perfboard]
    |-- GPIO 1,6,34,38 --> Servo PWM signals
    |-- GPIO 4,36      --> ESC PWM signals
    |-- GPIO 11,12     --> BNO055 (I2C)
    |-- GPIO 14,15     --> Ultrasonic (Trig/Echo)
    |-- 3V3            --> BNO055 VCC, Ultrasonic VCC
    |-- VSYS           --> ESC 1 BEC 5V input
```

---

## Notes

- All signal traces carry low current; the perfboard's point-to-point wiring is adequate for PWM, I2C, and digital trigger/echo signals.

---

*Companion board to the DRACARYS Power Distribution PCB.*