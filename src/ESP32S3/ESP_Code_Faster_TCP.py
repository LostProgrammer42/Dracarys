# =============================================================================
#  TEAM DRACARYS — ESP32 Dual-Core TCP Controller (Optimised)
#  Microcontroller : ESP32-S3
#  Role            : Runs on each ESP32 link board. Uses dual-core execution —
#                    Core-1 reads IMU and ultrasonic continuously; Core-0
#                    handles TCP networking, command parsing, servo/ESC actuation,
#                    and telemetry replies. This separation eliminates sensor
#                    blocking from the control loop.
#  Protocol        : TCP (newline-delimited JSON)
#  Modifications   : Dual-core architecture added over ESP32_Final_Code.py.
#                    sensor_loop() runs on Core-1 via _thread. Shared state
#                    protected by sensor_lock. Ultrasonic throttled to every
#                    20 iterations to reduce Core-1 stall time.
# =============================================================================

import machine
import network
import socket
import time
import json
import _thread
from machine import Pin, PWM
from bno055 import BNO055

# ============================================================
# WiFi Credentials
# ============================================================
SSID      = "YOUR_SSID"
PASSWORD  = "YOUR_PASSWORD"
TCP_PORT  = 12345
DEVICE_ID = 0

# ============================================================
# Servo Setup
# ============================================================
def angle_to_u16_duty(angle, min_a=0, max_a=180, min_d=1802, max_d=7864):
    angle = max(min_a, min(max_a, angle))
    return int((angle - min_a) * (max_d - min_d) / (max_a - min_a)) + min_d

def set_servo(pwm, angle):
    pwm.duty_u16(angle_to_u16_duty(angle))

servo_gimbal_roll  = PWM(Pin(38), freq=50)
servo_gimbal_pitch = PWM(Pin(1),  freq=50)
servo_joint_yaw    = PWM(Pin(34), freq=50)
servo_joint_pitch  = PWM(Pin(6),  freq=50)

SERVOS = {
    "gimbal_roll":  servo_gimbal_roll,
    "gimbal_pitch": servo_gimbal_pitch,
    "joint_yaw":    servo_joint_yaw,
    "joint_pitch":  servo_joint_pitch,
}

set_servo(servo_gimbal_roll,  90)
set_servo(servo_gimbal_pitch, 90)
set_servo(servo_joint_yaw,    180)
set_servo(servo_joint_pitch,  90)

# ============================================================
# ESC Setup
# ============================================================
def throttle_to_duty(norm):
    norm = max(0.0, min(1.0, norm))
    return int(((1000 + norm * 1000) / 20000) * 65535)

esc1 = PWM(Pin(36), freq=50)
esc2 = PWM(Pin(4),  freq=50)

ESCS = {"esc1": esc1, "esc2": esc2}

def set_esc(name, norm):
    if name in ESCS:
        ESCS[name].duty_u16(throttle_to_duty(norm))

def zero_escs():
    esc1.duty_u16(throttle_to_duty(0))
    esc2.duty_u16(throttle_to_duty(0))

zero_escs()

# ============================================================
# BNO055 IMU  — exact pins from working original
# ============================================================
CALIB_FILE = "bno055_calib.json"

i2c_imu = machine.I2C(0, sda=Pin(11), scl=Pin(12), freq=400_000)
imu     = None

try:
    imu = BNO055(i2c_imu, address=0x28)
    print("BNO055 OK")
except Exception as e:
    print("BNO055 init failed:", e)

def save_calibration():
    try:
        offsets = imu.sensor_offsets()
        with open(CALIB_FILE, "w") as f:
            json.dump(list(offsets), f)
        print("Calibration saved!")
    except Exception as e:
        print("Save calibration failed:", e)

def load_calibration():
    try:
        with open(CALIB_FILE, "r") as f:
            data = json.load(f)
        imu.set_offsets(bytes(data))
        print("Calibration loaded!")
        return True
    except OSError:
        print("No calibration file – manual calibration required.")
        return False

# ============================================================
# Shared Sensor State
# Written exclusively by Core-1 sensor_loop().
# Read exclusively by Core-0 network loop (snapshot under lock).
# _imu_ready is the single source of truth for calibration state.
# ============================================================
sensor_lock = _thread.allocate_lock()

sensor_data = {
    "quat":      [1.0, 0.0, 0.0, 0.0],
    "gyro":      [0.0, 0.0, 0.0],
    "distance":  None,
    "calibrated": False,   # exposed to base station in telemetry
    "_imu_ready": False,   # internal — controls whether Core-1 reads IMU
}

# Startup: try loading saved calibration before launching Core-1
if imu:
    if load_calibration():
        time.sleep(0.5)
        sensor_data["_imu_ready"]  = True
        sensor_data["calibrated"]  = True
        print("IMU ready from saved calibration")

# ============================================================
# Ultrasonic Sensor
# ============================================================
trig = machine.Pin(14, machine.Pin.OUT)
echo = machine.Pin(15, machine.Pin.IN)

def get_distance():
    trig.value(0)
    time.sleep_us(2)
    trig.value(1)
    time.sleep_us(10)
    trig.value(0)

    timeout = 5_000

    t = time.ticks_us()
    while echo.value() == 0:
        if time.ticks_diff(time.ticks_us(), t) > timeout:
            return None

    t = time.ticks_us()
    while echo.value() == 1:
        if time.ticks_diff(time.ticks_us(), t) > timeout:
            return None

    return round((time.ticks_diff(time.ticks_us(), t) * 0.0343) / 2, 2)

# ============================================================
# Core-1: Sensor Loop
#
# Priority 1 — IMU         : every iteration
# Priority 2 — Ultrasonic  : every ULTRASONIC_EVERY_N iterations
#
# Never touches network, servos, or ESCs.
# All shared state written under sensor_lock.
# ============================================================
ULTRASONIC_EVERY_N = 20

def sensor_loop():
    iteration = 0

    while True:
        quat = [1.0, 0.0, 0.0, 0.0]
        gyro = [0.0, 0.0, 0.0]

        if imu:
            # Read _imu_ready without holding lock during I2C
            with sensor_lock:
                ready = sensor_data["_imu_ready"]

            if not ready:
                # Advance calibration in background
                try:
                    s, g, a, m = imu.cal_status()
                    print(f"Cal: sys={s} gyro={g} accel={a} mag={m}")
                    if s == 3 and g == 3 and a == 3 and m == 3:
                        save_calibration()
                        with sensor_lock:
                            sensor_data["_imu_ready"]  = True
                            sensor_data["calibrated"]  = True
                        print("IMU fully calibrated!")
                except Exception as e:
                    print("cal_status error:", e)

            else:
                # IMU is ready — read quaternion and gyro
                try:
                    q    = imu.quaternion()
                    quat = [round(q[0],4), round(q[1],4),
                            round(q[2],4), round(q[3],4)]
                except Exception as e:
                    print("IMU quat error:", e)

                try:
                    g    = imu.gyro()
                    gyro = [round(g[0],3), round(g[1],3), round(g[2],3)]
                except Exception as e:
                    print("IMU gyro error:", e)

        # Ultrasonic — only every N iterations
        # get_distance() may block up to 30 ms but only Core-1 stalls
        measure_dist = (iteration % ULTRASONIC_EVERY_N == 0)
        dist = get_distance() if measure_dist else None

        # Commit to shared state — lock held for microseconds only
        with sensor_lock:
            sensor_data["quat"] = quat
            sensor_data["gyro"] = gyro
            if measure_dist:
                sensor_data["distance"] = dist

        iteration += 1
        time.sleep_ms(2)   # yield so Core-0 isn't starved

# ============================================================
# WiFi
# ============================================================
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.connect(SSID, PASSWORD)
print("Connecting to WiFi...")
while not wlan.isconnected():
    time.sleep(1)
print("Connected! IP:", wlan.ifconfig()[0])

# ============================================================
# TCP Server
# ============================================================
def safe_close(sock):
    try:
        sock.close()
    except Exception:
        pass

addr   = socket.getaddrinfo('0.0.0.0', TCP_PORT)[0][-1]
server = socket.socket()
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(addr)
server.listen(1)
print(f"Listening on port {TCP_PORT}")

# ============================================================
# Launch Core-1 AFTER WiFi is up, BEFORE accepting connections
# ============================================================
_thread.start_new_thread(sensor_loop, ())
print("Sensor loop running on Core-1")

# ============================================================
# Core-0: Command + Network Loop
#
# recv → parse → actuate servos/ESCs → snapshot sensor_data → send
#
# No I2C. No ultrasonic. No blocking sensor calls whatsoever.
# Sensor snapshot under lock takes microseconds.
# ============================================================
while True:
    print("Waiting for connection...")
    client, caddr = server.accept()
    client.settimeout(5.0)
    client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print("Client connected:", caddr)

    recv_buf = b""

    while True:
        try:
            chunk = client.recv(1024)
            if not chunk:
                print("Client disconnected (clean)")
                break

            recv_buf += chunk

            while b"\n" in recv_buf:
                line, recv_buf = recv_buf.split(b"\n", 1)
                line = line.strip()
                if not line:
                    continue

                cmd = json.loads(line.decode())

                # Actuate immediately — no waiting for anything
                for key in ("gimbal_roll", "gimbal_pitch",
                            "joint_yaw",   "joint_pitch"):
                    if key in cmd:
                        set_servo(SERVOS[key], float(cmd[key]))

                for key in ("esc1", "esc2"):
                    if key in cmd:
                        set_esc(key, float(cmd[key]))

                # Snapshot latest sensor state — lock held for microseconds
                with sensor_lock:
                    snap = {
                        "id":         DEVICE_ID,
                        "quat":       sensor_data["quat"],
                        "gyro":       sensor_data["gyro"],
                        "distance":   sensor_data["distance"],
                        "calibrated": sensor_data["calibrated"],
                    }

                client.send((json.dumps(snap) + "\n").encode())

        except OSError as e:
            if e.args[0] == 116:   # ETIMEDOUT — keep waiting
                continue
            print("Client disconnected:", e)
            break

    safe_close(client)
    zero_escs()
