# ESP32-S3 — Link Board Firmware

## Target Platform

**Microcontroller:** ESP32-S3 (dual-core Xtensa LX7, 240 MHz, 512 KB SRAM, 8 MB flash)  
**Firmware runtime:** MicroPython (v1.23+)  
**Role in the system:** One ESP32-S3 board sits on each physical link of the DRACARYS drone. It receives JSON command packets from the laptop controller over WiFi, drives four PWM outputs (two ESCs + two servos for the gimbal, plus two more servos for the joint), reads orientation from a BNO055 9-axis IMU over I2C, measures altitude with an HC-SR04 ultrasonic sensor over GPIO, and sends back a telemetry packet on every command received.

---

## How the Three Firmware Files Relate — Evolution of the Code

This folder contains **three versions** of the same firmware, representing the development history of the project. They are all kept because each one introduced a significant architectural change.

### Version 1 — `ESP32_Test.py` (Single-Core, TCP, Sequential)

This was the **original firmware**, first written when the project used a Raspberry Pi Pico W. When the hardware was upgraded to ESP32-S3, the pin numbers were remapped (the old Pico GPIO numbers are preserved in comments as `#RPI PICO -> ESP32` for reference) but the architecture was kept identical.

**How it works:** Everything runs in one loop on one core. The main loop waits for a TCP client to connect, then for each command received it: sets servos → sets ESCs → reads IMU → reads ultrasonic → sends telemetry. All of these happen **sequentially in that order, every single time**.

---

### Version 2 — `ESP_Code_Faster_TCP.py` (Dual-Core, TCP, Parallel)

This version **offloads all sensor reading to Core-1** using MicroPython's `_thread` module, while Core-0 handles only networking and actuation. A mutex (`sensor_lock`) protects the shared `sensor_data` dictionary that both cores access.

**What changed from Version 1:**
- A `sensor_loop()` function runs permanently on Core-1. It reads the IMU every 2 ms and the ultrasonic every 20 iterations (to avoid Core-1 stalling frequently).
- Core-0's main loop no longer calls `read_imu()` or `get_distance()` — it only grabs a snapshot of `sensor_data` under the lock (takes microseconds) and immediately sends the reply.
- IMU calibration monitoring is moved entirely into Core-1's background loop.
- The ultrasonic timeout is tightened from 30 ms to 5 ms (acceptable now that it only affects Core-1, not the network loop).

**The protocol remains TCP** (same as Version 1). The transport layer is unchanged — only the internal threading architecture changed.

**Status:** Recommended for flight. Eliminates sensor-induced latency from the control loop.

---

### Version 3 — `ESP_Code_Faster_UDP.py` (Dual-Core, UDP, Parallel)

This version takes the dual-core architecture of Version 2 and **replaces TCP with UDP** as the transport protocol.

**What changed from Version 2:**
- Socket type changed from `SOCK_STREAM` (TCP) to `SOCK_DGRAM` (UDP).
- `server.accept()` and the connection loop are removed — UDP has no connection state.
- `server.recvfrom(1024)` replaces `client.recv()` — returns both data and the sender's address.
- `server.sendto(data, addr)` replaces `client.send()` — sends reply back to whoever sent the command.
- No reconnection logic is needed. If the laptop restarts, it just starts sending UDP packets again.

**Why UDP?** TCP adds connection setup overhead (handshake), guaranteed delivery retransmission delays, and head-of-line blocking. For a flight controller sending 50 packets per second, a dropped packet is better discarded than retransmitted late. UDP reduces round-trip latency at the cost of no delivery guarantee.

**Note:** The laptop-side controller (`controller_2_link_V8.py`) actually uses UDP sockets (`SOCK_DGRAM`) even though the variable is named `tcp_socks` — a legacy naming artifact. This version is the correct ESP32 counterpart for that controller.

**Status:** Used for latency benchmarking and actual flight sessions.

---


## Hardware Connections and Block Diagram

### Connected Peripherals

| Peripheral | Model | Interface | Role |
|------------|-------|-----------|------|
| IMU | BNO055 | I2C (400 kHz) | Orientation quaternion + gyro |
| Ultrasonic | HC-SR04 | GPIO (TRIG/ECHO) | Altitude / distance measurement |
| Gimbal Roll Servo | Standard 50 Hz servo | PWM | Tilts gimbal in roll axis |
| Gimbal Pitch Servo | Standard 50 Hz servo | PWM | Tilts gimbal in pitch axis |
| Joint Yaw Servo | Standard 50 Hz servo | PWM | Rotates the inter-link joint in yaw |
| Joint Pitch Servo | Standard 50 Hz servo | PWM | Rotates the inter-link joint in pitch |
| ESC 1 | Skywalker 40A | PWM (1000–2000 µs) | Controls brushless motor 1 |
| ESC 2 | Skywalker 40A | PWM (1000–2000 µs) | Controls brushless motor 2 |
| WiFi | ESP32-S3 internal | 802.11b/g/n | Command/telemetry link to laptop |

### GPIO Pin Assignment

| GPIO | Direction | Connected to | Signal |
|------|-----------|--------------|--------|
| 38 | OUT (PWM) | Gimbal Roll Servo | 50 Hz PWM, 1–2 ms pulse |
| 1 | OUT (PWM) | Gimbal Pitch Servo | 50 Hz PWM, 1–2 ms pulse |
| 34 | OUT (PWM) | Joint Yaw Servo | 50 Hz PWM, 1–2 ms pulse |
| 6 | OUT (PWM) | Joint Pitch Servo | 50 Hz PWM, 1–2 ms pulse |
| 36 | OUT (PWM) | ESC 1 | 50 Hz PWM, 1000–2000 µs |
| 4 | OUT (PWM) | ESC 2 | 50 Hz PWM, 1000–2000 µs |
| 11 | I/O (I2C SDA) | BNO055 SDA | I2C data |
| 12 | OUT (I2C SCL) | BNO055 SCL | I2C clock |
| 14 | OUT (GPIO) | HC-SR04 TRIG | 10 µs trigger pulse |
| 15 | IN (GPIO) | HC-SR04 ECHO | Echo return pulse |

### Communication Block Diagram
```
Communication flow:

  Laptop                          ESP32-S3
  ──────                          ────────
  Send JSON command ─────────────►  Parse JSON
  {"gimbal_roll": 95,               Set servos (PWM)
   "gimbal_pitch": 88,              Set ESCs (PWM)
   "esc1": 0.15,                    Read IMU (I2C)
   "esc2": 0.15}                    Read ultrasonic (GPIO)
                                    Build telemetry JSON
  Receive telemetry ◄─────────────  Send telemetry
  {"id": 0,
   "quat": [w,x,y,z],
   "gyro": [x,y,z],
   "distance": 23.4,
   "calibrated": true}
```

---

## Detailed Code Walkthrough

All three files share the same peripheral setup sections. The differences are only in the network and threading architecture. Each section is described once below.

---

### Section 1 — Configuration Constants

```python
SSID      = "YOUR_SSID"
PASSWORD  = "YOUR_PASSWORD"
TCP_PORT  = 12345
DEVICE_ID = 0
```

- **`SSID` / `PASSWORD`** — WiFi network credentials. Must match the hotspot all devices are connected to. **Change these before deploying.**
- **`TCP_PORT`** — Port number the ESP32 listens on. Must match `TCP_PORT = 12345` in the laptop controller.
- **`DEVICE_ID`** — Identifies which link this board is. `0` = base link, `1` = tip link. The laptop controller uses this field in the telemetry to know which board sent the packet.

---

### Section 2 — Servo Setup and PWM

```python
def angle_to_u16_duty(angle, min_a=0, max_a=180, min_d=1802, max_d=7864):
    angle = max(min_a, min(max_a, angle))
    return int((angle - min_a) * (max_d - min_d) / (max_a - min_a)) + min_d

def set_servo(pwm, angle):
    pwm.duty_u16(angle_to_u16_duty(angle))
```

Standard servo PWM protocol: a 50 Hz signal with pulse width between 1 ms (0°) and 2 ms (180°). MicroPython's `duty_u16()` takes a value from 0 to 65535 representing 0% to 100% duty cycle of the 20 ms period.

- 1 ms pulse = 1/20 ms = 5% duty = `65535 × 0.05 = 3276` raw units. The calibrated minimum (`min_d = 1802`) and maximum (`max_d = 7864`) were measured empirically to match the actual servo travel.
- `angle_to_u16_duty()` linearly maps 0°–180° to `1802–7864` and clamps inputs outside range.

**Four servos are initialised:**

| Variable | GPIO | Initial angle | Purpose |
|----------|------|--------------|---------|
| `servo_gimbal_roll` | 38 | 90° (neutral) | Tilts the gimbal laterally |
| `servo_gimbal_pitch` | 1 | 90° (neutral) | Tilts the gimbal fore/aft |
| `servo_joint_yaw` | 34 | 180° | Sets inter-link yaw |
| `servo_joint_pitch` | 6 | 90° (neutral) | Sets inter-link pitch |

**Pin mapping note (from RPi Pico original → ESP32-S3):**
```
Pico GPIO 9  → ESP32 GPIO 34   (joint yaw)
Pico GPIO 13 → ESP32 GPIO 38   (gimbal roll)
Pico GPIO 18 → ESP32 GPIO 1    (gimbal pitch)
Pico GPIO 22 → ESP32 GPIO 6    (joint pitch)
```

---

### Section 3 — ESC Setup and PWM

```python
def throttle_to_duty(norm):
    norm = max(0.0, min(1.0, norm))
    us   = 1000 + norm * 1000
    return int((us / 20000) * 65535)
```

ESCs (Electronic Speed Controllers) for brushless motors use the same 50 Hz PWM protocol as servos, but the meaningful range is **1000 µs (motor off) to 2000 µs (full throttle)**:

- `norm = 0.0` → `us = 1000 µs` → motor disarmed / zero throttle
- `norm = 1.0` → `us = 2000 µs` → full throttle
- `(us / 20000)` converts microseconds to a fraction of the 20 ms period, then `× 65535` gives the 16-bit duty value.

Both ESCs are initialised at zero throttle (`throttle_to_duty(0)`) on startup. This is the **arming sequence** — ESCs require seeing a zero-throttle signal before they accept any throttle commands.

**Pin mapping (from RPi Pico original → ESP32-S3):**
```
Pico GPIO 11 → ESP32 GPIO 36   (ESC 1)
Pico GPIO 20 → ESP32 GPIO 4    (ESC 2)
```

---

### Section 4 — BNO055 IMU (I2C)

```python
i2c_imu = machine.I2C(0, sda=Pin(11), scl=Pin(12), freq=400_000)
imu = BNO055(i2c_imu, address=0x28)
```

The **BNO055** is a 9-axis IMU (accelerometer + gyroscope + magnetometer) with an onboard sensor fusion processor. It outputs an orientation quaternion directly — no Kalman filtering needed on the microcontroller.

- Uses **I2C bus 0** at **400 kHz** (fast mode).
- I2C address `0x28` (default when the BNO055 ADR pin is low).
- Returns a quaternion `(w, x, y, z)` representing absolute orientation in the Earth frame.

**Calibration system:**

The BNO055 requires one-time manual calibration (move the sensor through different orientations until sys/gyro/accel/mag all reach status 3). Offsets are then saved to a JSON file on the ESP32's flash (`bno055_calib.json`) so the sensor starts calibrated on every subsequent boot:

```python
def save_calibration():
    offsets = imu.sensor_offsets()         # read raw offsets from chip
    json.dump(list(offsets), f)            # write to flash as JSON

def load_calibration():
    data = json.load(f)
    imu.set_offsets(bytes(data))           # write offsets back to chip at boot
```

In `ESP32_Test.py`, calibration status is checked inline in `read_imu()` every time the function is called — if not yet calibrated, it calls `check_and_save_calibration()` and returns an identity quaternion `(1,0,0,0)` as a safe fallback.

In the dual-core versions (`ESP_Code_Faster_TCP.py` and `ESP_Code_Faster_UDP.py`), calibration monitoring is moved entirely into Core-1's `sensor_loop()`, running continuously in background without blocking the network loop.

**Pin mapping (from RPi Pico original → ESP32-S3):**
```
Pico GPIO 16 (SDA) → ESP32 GPIO 11
Pico GPIO 17 (SCL) → ESP32 GPIO 12
(Note: the code comment says 42/41 — these are intermediate remapping notes; final pins are 11/12)
```

---

### Section 5 — HC-SR04 Ultrasonic Sensor (GPIO)

```python
trig = machine.Pin(14, machine.Pin.OUT)
echo = machine.Pin(15, machine.Pin.IN)

def get_distance():
    trig.value(1)
    time.sleep_us(10)           # 10 µs trigger pulse
    trig.value(0)

    # Wait for echo to go HIGH (pulse has started)
    while echo.value() == 0: ...

    # Measure how long echo stays HIGH
    while echo.value() == 1: ...

    distance = (pulse_duration_us × 0.0343) / 2   # speed of sound / 2 (round trip)
    return round(distance, 2)   # centimetres
```

**How HC-SR04 works:**
1. Send a 10 µs HIGH pulse on TRIG — this fires an ultrasonic burst.
2. The sensor raises ECHO HIGH when it transmits the burst.
3. ECHO goes LOW when the echo returns.
4. The duration of the HIGH pulse on ECHO = time for sound to travel to the object and back.
5. Distance = `(time_µs × 343 m/s) / 2 / 1,000,000` = `time_µs × 0.0343 / 2` cm.

**Timeout differences between versions:**
- `ESP32_Test.py`: timeout = **30,000 µs (30 ms)** — generous, because it runs on the single core (there is no Core-1 stalling to worry about but the main loop blocks for the full duration).
- `ESP_Code_Faster_TCP.py` / `ESP_Code_Faster_UDP.py`: timeout = **5,000 µs (5 ms)** — tighter, because only Core-1 stalls during ultrasonic reads; shorter timeout limits how long Core-1 blocks and reduces worst-case sensor latency.

**Pin mapping (from RPi Pico original → ESP32-S3):**
```
Pico GPIO 3 → ESP32 GPIO 14   (TRIG)
Pico GPIO 4 → ESP32 GPIO 15   (ECHO)
```

---

### Section 6 — WiFi Connection

```python
wlan = network.WLAN(network.STA_IF)   # Station mode (connects to existing AP)
wlan.active(True)
wlan.connect(SSID, PASSWORD)
while not wlan.isconnected():
    time.sleep(1)
print("Connected! IP:", wlan.ifconfig()[0])   # Print IP for the laptop to use
```

The ESP32 connects in **station mode** (STA) — it joins an existing WiFi network rather than creating its own. The IP address is dynamically assigned by DHCP. On successful connection, it prints the IP to the REPL — **this IP must be copied into the laptop controller's `PICO_IPS` dictionary**.

---

### Section 7 — Network Architecture (differs between versions)

#### `ESP32_Test.py` — TCP Server, Single Core

```python
server = socket.socket()                        # SOCK_STREAM = TCP
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(('0.0.0.0', TCP_PORT))
server.listen(1)

while True:
    client, caddr = server.accept()             # BLOCKING — waits for one client
    client.settimeout(5.0)

    while True:
        chunk = client.recv(1024)               # receive command bytes
        # ... parse JSON, set servos, set ESCs, read IMU, read ultrasonic ...
        client.send(telemetry_json.encode())    # send telemetry back
```

**TCP** (Transmission Control Protocol) is a **connection-oriented** protocol. The server calls `accept()` once and then handles one client exclusively. If the laptop disconnects, `recv()` returns empty bytes — the inner loop breaks, ESCs are zeroed, and `accept()` is called again waiting for the next connection.

**The critical limitation:** In the inner loop, `read_imu()` and `get_distance()` are called synchronously after every command. With a 30 ms ultrasonic timeout, the round-trip time for a command-response cycle is at minimum 30 ms, limiting effective control rate to ~33 Hz and introducing jitter whenever the ultrasonic times out.

---

#### `ESP_Code_Faster_TCP.py` — TCP Server, Dual Core

```python
# ── Core-1: sensor_loop() ──────────────────────────────────
def sensor_loop():
    iteration = 0
    while True:
        # Read IMU every iteration (~every 2 ms)
        if ready:
            quat = imu.quaternion()
            gyro = imu.gyro()

        # Read ultrasonic only every 20 iterations (~every 40 ms)
        if iteration % 20 == 0:
            dist = get_distance()

        with sensor_lock:          # update shared dict under mutex
            sensor_data["quat"] = quat
            sensor_data["gyro"] = gyro
            if measure_dist:
                sensor_data["distance"] = dist

        iteration += 1
        time.sleep_ms(2)           # yield to Core-0

_thread.start_new_thread(sensor_loop, ())   # launch on Core-1

# ── Core-0: network loop ───────────────────────────────────
while True:
    client, caddr = server.accept()
    while True:
        chunk = client.recv(1024)
        # parse → set servos → set ESCs
        with sensor_lock:          # snapshot takes microseconds
            snap = dict(sensor_data)
        client.send(json.dumps(snap).encode())
```

**Key change:** Core-0 never calls `imu.quaternion()` or `get_distance()` directly. It only reads the pre-computed snapshot from `sensor_data` under a brief lock. Core-1 runs its sensor loop indefinitely in the background.

**`sensor_lock`** is a mutual exclusion lock (`_thread.allocate_lock()`). It prevents both cores from reading/writing `sensor_data` at the same time. The lock is held for microseconds (just long enough to copy values), so neither core waits long.

**Ultrasonic throttling:** Reading ultrasonic every 20 iterations means every ~40 ms (20 × 2 ms sleep). This matches the HC-SR04's practical measurement rate and prevents Core-1 from blocking frequently on the 5 ms timeout.

---

#### `ESP_Code_Faster_UDP.py` — UDP Server, Dual Core

The sensor loop on Core-1 is **identical** to the TCP version. The only change is the socket type on Core-0:

```python
# TCP version:
server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)   # connection-oriented
server.listen(1)
client, addr = server.accept()      # blocking accept
client.recv(1024)                   # receive from connected client
client.send(data)                   # send to connected client

# UDP version:
server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)    # connectionless
# no listen(), no accept()
data, addr = server.recvfrom(1024)  # receive datagram + sender address
server.sendto(reply, addr)          # send reply to whoever sent the command
```

**UDP** (User Datagram Protocol) is **connectionless**. There is no handshake, no connection state, and no retransmission of lost packets. Each `recvfrom()` call receives one complete datagram (one JSON command) along with the sender's IP and port. The reply is sent back to that address with `sendto()`.

**Why this matters for a flight controller:**
- No connection setup delay — the laptop can start sending immediately after boot.
- If a packet is lost, the next command arrives and is acted on — there is no retransmission delay.
- If the laptop restarts, the ESP32 simply starts responding to the new source address with no reconnection needed.
- Total round-trip latency is lower because TCP's acknowledgement and buffering mechanisms are absent.

---

### Section 8 — Telemetry Packet Format

All three versions send and receive the same JSON format, newline-terminated:

**Command (Laptop → ESP32):**
```json
{
  "gimbal_roll":  90.0,
  "gimbal_pitch": 88.0,
  "joint_yaw":    180.0,
  "joint_pitch":  90.0,
  "esc1":         0.15,
  "esc2":         0.15
}
```

**Telemetry (ESP32 → Laptop):**
```json
{
  "id":         0,
  "quat":       [1.0, 0.0, 0.0, 0.0],
  "gyro":       [0.0, 0.0, 0.0],
  "distance":   23.45,
  "calibrated": true
}
```

- `id` — which ESP32 board this came from (0 or 1).
- `quat` — orientation quaternion `[w, x, y, z]` in the Earth reference frame.
- `gyro` — angular velocity `[x, y, z]` in degrees/second.
- `distance` — distance to ground in centimetres, or `null` if the ultrasonic timed out.
- `calibrated` — `true` once the BNO055 has reached full calibration (sys=3, gyro=3, accel=3, mag=3).

---

## Setup and Flashing Instructions

### Step 1 — Install esptool

```bash
pip install esptool
```

### Step 2 — Download MicroPython for ESP32-S3

Download the latest `.bin` from: https://micropython.org/download/ESP32_GENERIC_S3/

### Step 3 — Find your serial port

- **Windows:** Device Manager → Ports (COM & LPT) → look for CP210x or CH340
- **Linux/Mac:** `ls /dev/tty*` before and after plugging in — the new entry is your port (e.g. `/dev/ttyUSB0`)

### Step 4 — Flash MicroPython

```bash
# Erase existing flash completely
esptool.py --chip esp32s3 --port /dev/ttyUSB0 erase_flash

# Flash MicroPython firmware
esptool.py --chip esp32s3 --port /dev/ttyUSB0 --baud 460800 \
  write_flash -z 0x0 ESP32_GENERIC_S3-<version>.bin
```

Replace `/dev/ttyUSB0` with your actual port, and `<version>` with the filename you downloaded.

### Step 5 — Upload the BNO055 driver

The BNO055 MicroPython driver (`bno055.py`) must be on the ESP32 filesystem. In Thonny IDE:
- Connect to the ESP32 (select correct port in bottom-right of Thonny)
- Open `bno055.py` from your computer: **File → Open → This Computer**
- Save it to the board: **File → Save as → MicroPython device → `bno055.py`**

### Step 6 — Edit WiFi credentials and Device ID

Open the chosen firmware file and update:

```python
SSID      = "YOUR_SSID"
PASSWORD  = "YOUR_PASSWORD"
DEVICE_ID = 0    # 0 for base link, 1 for tip link
```

### Step 7 — Upload the firmware as `main.py`

In Thonny, open your chosen firmware file, then **File → Save as → MicroPython device → `main.py`**. MicroPython runs `main.py` automatically on every boot.

### Step 8 — Verify boot output

Open Thonny's shell (REPL) or any serial terminal at 115200 baud. On successful boot:

```
BNO055 OK
Calibration loaded!
Connected! IP: 10.x.x.x          ← copy this IP into the laptop controller
Listening on port 12345
Sensor loop running on Core-1    ← dual-core versions only
Waiting for connection...
```

---

## Which File to Use — Quick Reference

| Use case | File |
|----------|------|
| First-time pin validation / debugging | `ESP32_Test.py` |
| Flight with TCP laptop controller | `ESP_Code_Faster_TCP.py` |
| Flight with UDP laptop controller (current) | `ESP_Code_Faster_UDP.py` ← **use this** |
| Understanding original Pico-era architecture | `ESP32_Test.py` |

## References
https://github.com/micropython-IMU/micropython-bno055/tree/master
