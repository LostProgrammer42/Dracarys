# DRACARYS — `/src` Directory

This directory contains all source code for the **DRACARYS 2-link morphing drone** project. The system is split across two platforms that communicate over WiFi: an ESP32-S3 microcontroller embedded in each physical link of the drone, and a laptop-side Python controller that acts as the master brain.

---

## Subfolders at a Glance

| Subfolder | Platform | Language | Role |
|-----------|----------|----------|------|
| [`ESP32S3/`](./ESP32S3/) | ESP32-S3 microcontroller | MicroPython | Per-link firmware — drives motors, servos, reads IMU and ultrasonic, serves telemetry over WiFi |
| [`laptop_controller/`](./laptop_controller/) | Laptop / PC (Linux, Windows, macOS) | Python 3 | Master controller — wrench allocation, cascaded PID, WiFi communication, live dashboard |

---

## System Architecture Overview

```
                    ┌─────────────────────────────────┐
                    │         Laptop / PC             │
                    │     controller_code.py          │
                    │                                 │
                    │  ┌───────────────────────────┐  │
                    │  │  Cascaded PID Controller  │  │
                    │  │  Wrench Allocator (CVXPY) │  │
                    │  │  Live Matplotlib Dashboard│  │
                    │  └────────────┬──────────────┘  │
                    └───────────────┼─────────────────┘
                                    │ WiFi (UDP, port 12345)
                    ┌───────────────┴───────────────────┐
                    │        Same WiFi Hotspot          │
                    └──────┬────────────────────┬───────┘
                           │                    │
             ┌─────────────┴──┐      ┌──────────┴──────────┐
             │  ESP32-S3      │      │  ESP32-S3           │
             │  Link 0 (Base) │      │  Link 1 (Tip)       │
             │                │      │                     │
             │ BNO055 (I2C)   │      │  BNO055 (I2C)       │
             │ HC-SR04 (GPIO) │      │                     │
             │ 2× ESC (PWM)   │      │  2× ESC (PWM)       │
             │ 4× Servo (PWM) │      │  2× Servo (PWM)     │
             └────────────────┘      └─────────────────────┘
```

**Communication flow (each control tick, 100 Hz):**
1. Laptop sends a JSON command to each ESP32 `→` `{"gimbal_roll", "gimbal_pitch", "joint_yaw", "joint_pitch", "esc1", "esc2"}`. Where each term has its usual meaning.
2. Each ESP32 applies the command to its servos and ESCs, then immediately replies with telemetry `→` `{"id", "quat", "gyro", "distance", "calibrated"}`. Here, `id` refers to the link ID, `quat` refers to the IMU quaternion data, `gyro` refers to gyroscope readings, `distance` is the ultrasonic reading if available else it is NULL, `calibrated` refers to wether the IMU is calibrated or not.
3. Laptop ingests both telemetry packets, updates the PID state, recomputes the wrench, and sends the next command.

---

## Prerequisites — Install Everything First

### 1. Python Environment (Laptop)

Requires **Python 3.8+**. Install all dependencies with a single command:

```bash
pip install numpy scipy cvxpy matplotlib
```

> `cvxpy` automatically installs the **OSQP** solver it depends on. No separate solver installation is needed.

### 2. MicroPython Tooling (for ESP32-S3 flashing)

Install `esptool` to flash MicroPython onto the ESP32-S3 boards:

```bash
pip install esptool
```

Install **Thonny IDE** (recommended for uploading `.py` files to the board):
- Download from: https://thonny.org
- During first launch, select **MicroPython (ESP32)** as the interpreter and choose the correct serial port.

---

## Step-by-Step Deployment Flow

### Phase 1 — Flash MicroPython onto Each ESP32-S3

Repeat this for **both** ESP32-S3 boards (Link 0 and Link 1).

**Step 1.1 — Download MicroPython firmware**

Download the latest `.bin` for the ESP32-S3 from:
```
https://micropython.org/download/ESP32_GENERIC_S3/
```

**Step 1.2 — Find your serial port**

- **Windows:** Open Device Manager → Ports (COM & LPT) → look for a CP210x or CH340 entry (e.g. `COM5`).
- **Linux / macOS:** Run `ls /dev/tty*` before and after plugging in the board. The new entry is your port (e.g. `/dev/ttyUSB0` or `/dev/tty.usbserial-0001`).

**Step 1.3 — Erase existing flash**

```bash
esptool.py --chip esp32s3 --port /dev/ttyUSB0 erase_flash
```

Replace `/dev/ttyUSB0` with your actual port.

**Step 1.4 — Flash MicroPython**

```bash
esptool.py --chip esp32s3 --port /dev/ttyUSB0 --baud 460800 \
  write_flash -z 0x0 ESP32_GENERIC_S3-<version>.bin
```

Replace `<version>` with the exact filename you downloaded (e.g. `ESP32_GENERIC_S3-20240602-v1.23.0.bin`).

---

### Phase 2 — Upload the BNO055 Driver

The BNO055 IMU requires a MicroPython driver (`bno055.py`) that must be present on the ESP32 filesystem. It is not part of the standard MicroPython image.

Source: https://github.com/micropython-IMU/micropython-bno055

**In Thonny:**
1. Connect to the ESP32 — select the correct port in the bottom-right corner of Thonny.
2. Open `bno055.py` from your computer: **File → Open → This Computer**.
3. Save it to the board: **File → Save as → MicroPython device → `bno055.py`**.
4. Repeat steps `2` and `3` for `bno055_base.py`

---

### Phase 3 — Configure and Upload the Firmware

**Step 3.1 — Edit WiFi credentials and Device ID**

Open your chosen firmware file from `ESP32S3/` and update the top section:

```python
SSID      = "YourHotspotName"   # Must match your phone/router hotspot name
PASSWORD  = "YourPassword"
DEVICE_ID = 0    # 0 for the base link, 1 for the tip link
```

Set `DEVICE_ID = 0` on the first board and `DEVICE_ID = 1` on the second board. This ID appears in every telemetry packet so the laptop knows which board responded.

**Step 3.2 — Choose the correct firmware version**

| Use case | File to upload |
|----------|---------------|
| First-time pin validation / debugging | `ESP32_Test.py` |
| Flight with TCP laptop controller | `ESP_Code_Faster_TCP.py` |
| Normal flight / latency benchmarking | `ESP_Code_Faster_UDP.py` ← **recommended** |

**Step 3.3 — Upload as `main.py`**

In Thonny, open the chosen firmware file, then:
**File → Save as → MicroPython device → `main.py`**

MicroPython automatically runs `main.py` on every power-on.

---

### Phase 4 — Verify ESP32 Boot

Open Thonny's REPL (shell) or any serial terminal at **115200 baud**. On a successful boot you will see:

```
BNO055 OK
Calibration loaded!
Connected! IP: 10.x.x.x          ← note this IP
Listening on port 12345
Sensor loop running on Core-1    ← only in dual-core versions
Waiting for connection...
```

**Copy the IP address printed for each board** — you will need both IPs in the next phase.

---

### Phase 5 — IMU Calibration (First Boot Only)

If no calibration file exists on the board, you will see output like:

```
No calibration file found – manual calibration required.
Cal: sys=0 gyro=1 accel=0 mag=0
```
In such cases, the main firmware won't work, you will need to generate the calibration file via `IMU_Calib.py` and rerun the `main.py`. 

For calibration, run the `IMU_Calib.py` and move the IMU through different orientations:
- **Figure-8 motion** to calibrate the magnetometer.
- Place the device in a **single stable position** for a period of few seconds to allow the gyroscope to calibrate.
- Place the device in **6 different stable positions** for a period of few seconds to allow the accelerometer to calibrate.

Once all four values reach `3` (`sys=3 gyro=3 accel=3 mag=3`), calibration offsets are written to flash automatically. All future boots load them instantly with no movement required.

---

### Phase 6 — Set Up and Run the Laptop Controller

**Step 6.1 — Connect all devices to the same WiFi**

All three devices (laptop + both ESP32 boards) must be on the **same WiFi network**. The simplest approach is a mobile hotspot:
- Turn on a hotspot on your phone (with the same name and password as in the firmware on ESP).
- Connect the laptop to it.
- Power on both ESP32 boards — they auto-connect using the SSID hardcoded in their firmware.

**Step 6.2 — Update IP addresses in the controller script**

Open `laptop_controller/controller_code.py` and update:

```python
PICO_IPS = {
    0: "10.201.212.129",   # Replace with the actual IP of Link 0 (base)
    1: "10.201.212.180",   # Replace with the actual IP of Link 1 (tip)
}
TCP_PORT = 12345           # Must match the port in the ESP32 firmware
```

If you missed the IPs from the serial output, check your phone's hotspot settings under **Connected Devices** — all three clients (laptop + 2 ESP32s) will be listed there (for android users).

**Step 6.3 — Install Python dependencies (if not done already)**

```bash
pip install numpy scipy cvxpy matplotlib
```

**Step 6.4 — Run the controller**

```bash
python controller_code.py
```

A large Matplotlib dashboard window will open in **SIM MODE** — the physics simulation runs freely with no hardware connected. This is safe to explore at any time.

**Step 6.5 — Enable hardware mode**

Click the **SIM MODE** button in the dashboard. It switches to **HW MODE** and launches two background threads that connect to both ESP32s over UDP. The status overlay in the top-left shows `UDP: 2/2` when both boards are connected and responding.

> ⚠️ **Safety:** Keep the **ESC Limit slider** at 10-15% when first enabling hardware mode. The drone will not fly at this setting — it is for verifying motor spin direction and checking that commands reach the correct board. Increase the ESC limit in small increments only after confirming stable behaviour.

---

## Dashboard Quick Reference

| Control | Function |
|---------|----------|
| **ESC Limit slider** | Hard throttle ceiling for all motors (primary safety control — always start low) |
| **Altitude slider** | Sets target hover height in metres (0.0–0.5 m) |
| **Joystick pad** | Click and drag to apply lateral force (±8 N). Release to centre |
| **W / A / S / D keys** | Binary lateral force commands when the Matplotlib window is focused |
| **SIM / HW MODE button** | Toggles between simulation and live hardware |
| **ABORT button** | Emergency motor cut — sets all ESCs to zero instantly |
| **DISCONNECT button** | Cleanly closes all UDP sockets before powering down hardware |
| **Bend ↔ Linear buttons** | Triggers the 10-second morphing sequence between drone shapes |

> ⚠️ **Safety:** Do not disconnect the code before aborting, this will result in the code exiting, without sending the abort command and thus the propellers will remain in the same state as they were while clicking the button. The same holds for exiting by pressing `q`. In event of exiting before sending abort command, re-run the controller code, on clicking the `SIM_MODE` button, the code will reconnect to the ESPs and send the zero command given the ESC slider is at 0, thus stopping the propellers. 

---

## Log Files

Every run of the laptop controller automatically creates a timestamped log in the same directory as the script:

```
dracarys_log_YYYYMMDD_HHMMSS.txt
```

Each tick records desired and achieved wrenches, per-motor thrust and ESC values, gimbal angles, and all UDP packets to and from each ESP32. Use these files for post-flight analysis and PID gain tuning.

---

## Subfolder Descriptions

### `ESP32S3/`

**Target platform:** ESP32-S3 (dual-core Xtensa LX7, 240 MHz, 512 KB SRAM, 8 MB flash)
**Language:** MicroPython v1.23+

Contains three firmware files representing the evolution of the per-link firmware. All three share the same peripheral setup (I2C IMU, GPIO ultrasonic, PWM servos, PWM ESCs) — they differ only in networking protocol and threading architecture:

- **`ESP32_Test.py`** — Single-core, TCP, sequential. Original version ported from Raspberry Pi Pico W. All sensor reads and network operations happen serially in one loop. Useful for initial hardware validation and pin checking.
- **`ESP_Code_Faster_TCP.py`** — Dual-core, TCP. Sensor reading is offloaded to Core-1 using `_thread`, eliminating sensor-induced latency from the network loop on Core-0.
- **`ESP_Code_Faster_UDP.py`** — Dual-core, UDP. Replaces TCP with connectionless UDP for lower round-trip latency. This is the version used for actual flight. The laptop controller's `controller_code.py` uses UDP sockets and is the correct counterpart for this firmware.

Peripherals driven: BNO055 IMU (I2C @ 400 kHz), HC-SR04 ultrasonic (GPIO), 4× servos (PWM 50 Hz), 2× Skywalker 40A ESCs (PWM 50 Hz, 1000–2000 µs).

See [`ESP32S3/README.md`](./ESP32S3/README.md) for full pin assignments, wiring diagrams, and a detailed code walkthrough.

---

### `laptop_controller/`

**Target platform:** Laptop or PC running Python 3.8+ (Linux, Windows, macOS)
**Language:** Python 3

Contains `controller_code.py`, the master controller for the full 2-link drone system. It runs a 100 Hz control loop that:

1. Solves a **convex wrench allocation problem** (via CVXPY/OSQP) to compute the four motor thrusts and gimbal angles needed to achieve a desired force and torque.
2. Runs a **cascaded PID controller** for altitude hold and attitude stabilisation using IMU quaternion feedback.
3. **Communicates with both ESP32 boards** over UDP, sending JSON command packets and receiving telemetry (quaternion, gyro, ultrasonic distance) each tick.
4. Renders a **live Matplotlib dashboard** showing the 3D drone state, telemetry plots, gimbal angle table, ESC throttle bars, sliders, and interactive joystick.

Key physical parameters: 2.2 kg total mass, 0.45 m link length, 100 Hz loop rate, ±8 N lateral force range, 40° gimbal auto-abort threshold.

See [`laptop_controller/README.md`](./laptop_controller/README.md) for a full explanation of the physics, PID architecture, dashboard panels, and controller parameters.

---

## References

- MicroPython BNO055 driver: https://github.com/micropython-IMU/micropython-bno055
- MicroPython for ESP32-S3: https://micropython.org/download/ESP32_GENERIC_S3/
- CVXPY documentation: https://www.cvxpy.org
- Thonny IDE: https://thonny.org
