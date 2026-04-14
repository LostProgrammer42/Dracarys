import machine
import network
import socket
import time
import json
from machine import Pin, PWM
from bno055 import BNO055

# ============================================================
# WiFi Credentials
# ============================================================
SSID     = "YOUR_SSID"
PASSWORD = "YOUR_PASSWORD"
TCP_PORT  = 12345
DEVICE_ID = 0        # Link identifier: 0 = base station link

# ============================================================
# Servo Setup
# ============================================================
max_duty = 7864
min_duty = 1802

def angle_to_u16_duty(angle, min_a=0, max_a=180, min_d=1802, max_d=7864):
    angle = max(min_a, min(max_a, angle))
    conversion_factor = (max_d - min_d) / (max_a - min_a)
    return int((angle - min_a) * conversion_factor) + min_d

def set_servo(pwm, angle):
    duty = angle_to_u16_duty(angle)
    pwm.duty_u16(duty)

#RPI PICO -> ESP32
    #9 -> 34
    #13 -> 38
    #18 -> 1
    #22 -> 6
    
servo_gimbal_roll  = PWM(Pin(38), freq=50)   # Gimbal Roll
servo_gimbal_pitch = PWM(Pin(1), freq=50)   # Gimbal Pitch
servo_joint_yaw    = PWM(Pin(34),  freq=50)   # Joint Yaw
servo_joint_pitch  = PWM(Pin(6), freq=50)   # Joint Pitch

SERVOS = {
    "gimbal_roll":  servo_gimbal_roll,
    "gimbal_pitch": servo_gimbal_pitch,
    "joint_yaw":    servo_joint_yaw,
    "joint_pitch":  servo_joint_pitch,
}

# Initial positions
set_servo(servo_gimbal_roll,  90)
set_servo(servo_gimbal_pitch, 90)
set_servo(servo_joint_yaw,    180)
set_servo(servo_joint_pitch,  90)

# ============================================================
# ESC Setup  (1000 µs – 2000 µs  →  0.0 – 1.0 normalised)
# ============================================================
ESC_MIN_US  = 1000
ESC_MAX_US  = 2000

def throttle_to_duty(norm):
    norm = max(0.0, min(1.0, norm))
    us   = 1000 + norm * 1000
    return int((us / 20000) * 65535)

#RPI PICO -> ESP32
    #11 -> 36
    #20 -> 4
    
esc1 = PWM(Pin(36), freq=50)   # ESC 1
esc2 = PWM(Pin(4), freq=50)   # ESC 2

ESCS = {"esc1": esc1, "esc2": esc2}

def set_esc(name, norm):
    if name in ESCS:
        ESCS[name].duty_u16(throttle_to_duty(norm))

# Arm ESCs at zero throttle
esc1.duty_u16(throttle_to_duty(0))
esc2.duty_u16(throttle_to_duty(0))

# ============================================================
# BNO055 IMU  (I2C-0 on GP16/GP17)
# ============================================================
CALIB_FILE = "bno055_calib.json"

#RPI PICO -> ESP32
    #16 -> 42
    #17 -> 41
    

i2c_imu = machine.I2C(0, sda=Pin(11), scl=Pin(12), freq=400_000)
imu = None
imu_calibrated = False

try:
    imu = BNO055(i2c_imu, address=0x28)
    print("BNO055 OK on I2C-0 (GP16/17)")
except Exception as e:
    print("BNO055 init failed:", e)

def save_calibration():
    """Save BNO055 sensor offsets to flash."""
    try:
        offsets = imu.sensor_offsets()
        with open(CALIB_FILE, "w") as f:
            json.dump(list(offsets), f)
        print("Calibration saved!")
    except Exception as e:
        print("Save calibration failed:", e)

def load_calibration():
    """Load BNO055 sensor offsets from flash. Returns True on success."""
    try:
        with open(CALIB_FILE, "r") as f:
            data = json.load(f)
        imu.set_offsets(bytes(data))
        print("Calibration loaded from file!")
        return True
    except OSError:
        print("No calibration file found – manual calibration required.")
        return False

def check_and_save_calibration():
    """
    Called each loop iteration while not yet calibrated.
    Checks cal_status; saves offsets and sets imu_calibrated when fully done.
    Returns True once calibration is complete.
    """
    global imu_calibrated
    if imu_calibrated:
        return True
    try:
        sys, gyro, accel, mag = imu.cal_status()
        print(f"Cal status → sys:{sys} gyro:{gyro} accel:{accel} mag:{mag}")
        if sys == 3 and gyro == 3 and accel == 3 and mag == 3:
            print("Fully calibrated!")
            save_calibration()
            imu_calibrated = True
            return True
    except Exception as e:
        print("cal_status error:", e)
    return False

# --- Startup: try loading saved calibration ---
if imu:
    if load_calibration():
        time.sleep(0.5)   # let sensor apply offsets
        imu_calibrated = True
    else:
        imu_calibrated = False

def read_imu():
    """
    Return quaternion (w, x, y, z) or identity on error.
    If not yet calibrated, attempts to advance calibration in background.
    """
    if not imu:
        return (1.0, 0.0, 0.0, 0.0)
    if not imu_calibrated:
        check_and_save_calibration()
        return (1.0, 0.0, 0.0, 0.0)   # return identity until calibrated
    try:
        return imu.quaternion()
    except Exception as e:
        print("IMU read error:", e)
        return (1.0, 0.0, 0.0, 0.0)

def read_gyro():
    """Return angular velocity (x, y, z) in deg/s, or zeros on error."""
    if not imu or not imu_calibrated:
        return (0.0, 0.0, 0.0)
    try:
        return imu.gyro()
    except Exception as e:
        print("Gyro read error:", e)
        return (0.0, 0.0, 0.0)

# ============================================================
# Ultrasonic Sensor  (GP3 = TRIG, GP4 = ECHO)
# ============================================================

#RPI PICO -> ESP32
    #3 -> 14
    #4 -> 15
    

trig = machine.Pin(14, machine.Pin.OUT)
echo = machine.Pin(15, machine.Pin.IN)

def get_distance():
    """
    HC-SR04 distance measurement.
    Returns distance in centimetres (float) or None on timeout.
    """

    trig.value(0)
    time.sleep_us(2)
    trig.value(1)
    time.sleep_us(10)
    trig.value(0)

    timeout = 30_000  # 30 ms

    start_wait = time.ticks_us()
    while echo.value() == 0:
        if time.ticks_diff(time.ticks_us(), start_wait) > timeout:
            return None

    pulse_start = time.ticks_us()
    while echo.value() == 1:
        if time.ticks_diff(time.ticks_us(), pulse_start) > timeout:
            return None

    pulse_end      = time.ticks_us()
    pulse_duration = time.ticks_diff(pulse_end, pulse_start)
    distance       = (pulse_duration * 0.0343) / 2
    return round(distance, 2)

# ============================================================
# WiFi Connect
# ============================================================
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.connect(SSID, PASSWORD)
print("Connecting to WiFi...")
while not wlan.isconnected():
    time.sleep(1)
print("Connected! IP:", wlan.ifconfig()[0])

# ============================================================
# Socket Setup
# ============================================================
def safe_close(sock):
    try:
        sock.close()
    except Exception:
        pass

addr = socket.getaddrinfo('0.0.0.0', TCP_PORT)[0][-1]
server = socket.socket()
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(addr)
server.listen(1)
#server.setblocking(False)
print(f"Listening on port {TCP_PORT}")

client = None

# ============================================================
# Main Loop
#
# CLIENT → DEVICE  (JSON command packet):
# {
#   "gimbal_roll":  <0-180>,
#   "gimbal_pitch": <0-180>,
#   "joint_yaw":    <0-180>,
#   "joint_pitch":  <0-180>,
#   "esc1":         <0.0-1.0>,
#   "esc2":         <0.0-1.0>
# }
#
# DEVICE → CLIENT  (JSON sensor packet):
# {
#   "id":         <int>,
#   "quat":       [w, x, y, z],
#   "gyro":       [x, y, z],
#   "distance":   <cm | null>,
#   "calibrated": <bool>
# }
# ============================================================
while True:

    # -------- ACCEPT CLIENT (blocking — waits here until someone connects) --------
    print("Waiting for connection...")
    client, caddr = server.accept()
    client.settimeout(5.0)   # 5 s timeout per recv — detects stale connections
    print("Client connected:", caddr)

    # -------- SERVE CLIENT until an error occurs --------
    recv_buf = b""
    while True:
        try:
            chunk = client.recv(1024)
            if not chunk:
                # Remote closed connection gracefully
                print("Client disconnected (clean)")
                break

            recv_buf += chunk

            while b"\n" in recv_buf:
                line, recv_buf = recv_buf.split(b"\n", 1)
                line = line.strip()
                if not line:
                    continue

                cmd = json.loads(line.decode())
                print(cmd)
                for key in ("gimbal_roll", "gimbal_pitch", "joint_yaw", "joint_pitch"):
                    if key in cmd:
                        set_servo(SERVOS[key], float(cmd[key]))

                for key in ("esc1", "esc2"):
                    if key in cmd:
                        set_esc(key, float(cmd[key]))

                qw, qx, qy, qz = read_imu()
                gx, gy, gz     = read_gyro()
                dist           = get_distance()

                pkt = json.dumps({
                    "id":         DEVICE_ID,
                    "quat":       [round(qw, 4), round(qx, 4),
                                   round(qy, 4), round(qz, 4)],
                    "gyro":       [round(gx, 3), round(gy, 3), round(gz, 3)],
                    "distance":   dist,
                    "calibrated": imu_calibrated
                }) + "\n"
                client.send(pkt.encode())

        except OSError as e:
            if e.args[0] == 116:  # ETIMEDOUT
                continue
            print("Client disconnected:", e)
            break

    safe_close(client)
    client = None
    # Zero ESCs for safety whenever a client disconnects
    esc1.duty_u16(throttle_to_duty(0))
    esc2.duty_u16(throttle_to_duty(0))



