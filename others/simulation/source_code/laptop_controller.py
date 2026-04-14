# =============================================================================
#  DRACARYS — Laptop Controller
#  Runs entirely on the laptop. Talks to 4 Pico W boards over UDP/WiFi.
#
#  Architecture:
#    • Two background threads: IMU receiver + command sender (10 ms)
#    • Main thread: control loop + matplotlib visualisation
#
#  SET PICO IP ADDRESSES BELOW before running.
# =============================================================================

import numpy as np
import cvxpy as cp
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Slider, Button
import socket
import struct
import json
import threading
import time
from scipy.spatial.transform import Rotation

# =============================================================================
#  NETWORK CONFIG  — set the IP of each Pico W
# =============================================================================
PICO_IPS = {
    0: "192.168.X.X",   # Link 1
    1: "192.168.X.X",   # Link 2
    2: "192.168.X.X",   # Link 3
    3: "192.168.X.X",   # Link 4
}
UDP_PORT   = 5000
LAPTOP_IP  = ""         # bind to all interfaces

# Packet formats (must match firmware)
# IMU packets from Pico W are JSON strings (decoded from UDP payload):
# { "id": 0, "quat": [w,x,y,z], "gyro": [gx,gy,gz], "distance": 1.23, "calibrated": true }
# CMD packets to Pico W remain binary struct (low-latency).
# "distance" is metres from ultrasonic; -1.0 means sensor not on this board.
ULTRASONIC_LINK = 0   # which link_id carries the ultrasonic sensor
IMU_BUFSIZE     = 256 # max JSON packet size in bytes
# Command packet: link_id(u8) + thrust_a + thrust_b + gimbal_roll + gimbal_pitch + joint_yaw
# All angles in degrees. joint_yaw ignored by link 3 (no joint).
CMD_FMT  = '!Bfffff'     # uint8 + 5 floats = 21 bytes
CMD_SIZE = struct.calcsize(CMD_FMT)

# =============================================================================
#  PHYSICAL CONSTANTS
# =============================================================================
L           = 0.45
gimbal_L    = 0.18
half_gimbal = gimbal_L / 2
link_mass   = 0.9
M_total     = 4 * link_mass   # 3.6 kg
g           = 9.81
dt          = 0.01
AXIS_LIM    = 1.2
thrust_noise_std = 0.0        # zero for hardware (real noise is real)

MAX_FXY  = 4.0          # max lateral force (N) — keep low to avoid sensitive joystick
MAX_THRUST_N = 4.9           # max thrust per motor in Newtons

# =============================================================================
#  SHARED STATE  (written by network thread, read by control thread)
# =============================================================================
imu_lock      = threading.Lock()
imu_quats     = [np.array([1.,0.,0.,0.])] * 4  # [w,x,y,z] per link
imu_fresh     = [False] * 4                      # True if new data arrived
z_ultrasonic  = [-1.0]   # metres from ultrasonic; -1.0 = no reading yet
z_ultra_fresh = [False]  # True if a new reading arrived this tick

# Main body attitude from Link 0 IMU (used in HW mode to replace simulated R_body)
# omega is read directly from the gyro — no finite-difference needed
MAIN_IMU_LINK  = 0             # which link is the "body" IMU
hw_R_body      = [np.eye(3)]   # latest R_body from real IMU quaternion
hw_omega       = [np.zeros(3)] # latest omega from real gyro (rad/s, body frame)
imu_calibrated = [False] * 4   # True once each Pico's Mahony filter has settled

cmd_lock   = threading.Lock()
motor_cmds    = np.zeros(8)    # normalised thrust 0–1, indexed [M0A,M0B,...,M3A,M3B]
gimbal_cmds   = np.zeros((4,2)) # degrees [roll, pitch] per link,  shape (4,2)
joint_cmds    = np.zeros(3)    # degrees [yaw] for joints 1-3 (link 3 has no joint)

# =============================================================================
#  ROTATION HELPERS
# =============================================================================
def Rx(phi):
    c,s = np.cos(phi), np.sin(phi)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]])

def Ry(a):
    c,s = np.cos(a), np.sin(a)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])

def Rz(a):
    c,s = np.cos(a), np.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])

def vee(S):
    return np.array([S[2,1], S[0,2], S[1,0]])

def quat_to_R(q):
    """[w,x,y,z] → 3×3 rotation matrix"""
    return Rotation.from_quat([q[1],q[2],q[3],q[0]]).as_matrix()

# =============================================================================
#  GIMBAL ANGLE COMPUTATION
# =============================================================================
def compute_gimbal_angles_for_di(d_i, limit_deg=45.0, eps=1e-8):
    d = np.asarray(d_i, dtype=float)
    n = np.linalg.norm(d)
    if n < eps:
        return 0.0, 0.0, np.array([0.,0.,1.])
    d /= n
    dx = np.clip(d[0], -1.0, 1.0)
    pitch = np.arcsin(dx)
    c_pitch = np.cos(pitch)
    roll = 0.0 if abs(c_pitch) < eps else np.arctan2(-d[1], d[2])
    limit = np.deg2rad(limit_deg)
    roll_c  = float(np.clip(roll,  -limit, limit))
    pitch_c = float(np.clip(pitch, -limit, limit))
    d_aligned = Rx(roll_c) @ (Ry(pitch_c) @ np.array([0.,0.,1.]))
    d_aligned /= (np.linalg.norm(d_aligned) + eps)
    return roll_c, pitch_c, d_aligned


def compute_gimbal_directions_imu(R_links, R_body, F_body_des, limit_deg=45):
    """
    Use actual IMU rotation matrices for each link to compute gimbal IK.
    R_links[i] : world-frame rotation of link i (from Pico IMU)
    """
    F_world = R_body @ F_body_des
    d_world = F_world / (np.linalg.norm(F_world) + 1e-9)
    gimbal_angles, d_body_list = [], []
    for R_i in R_links:
        d_local = R_i.T @ d_world
        roll_i, pitch_i, d_local_achieved = compute_gimbal_angles_for_di(d_local, limit_deg)
        d_body_achieved = R_body.T @ (R_i @ d_local_achieved)
        gimbal_angles.append((roll_i, pitch_i))
        d_body_list.append(d_body_achieved)
    return gimbal_angles, d_body_list

# =============================================================================
#  FORWARD KINEMATICS  (IMU-based)
#  Chain: Link1 ── Joint1 ── Link2 ── Joint2 ── Link3 ── Joint3 ── Link4
# =============================================================================
def forward_kinematics_imu(R_links, R_body, L):
    p_fk = np.zeros(3)
    rotor_w, joints_w = [], [p_fk.copy()]
    for R_i in R_links:
        lc = p_fk + R_i @ np.array([L/2, 0, 0])
        rotor_w.append(lc + R_i @ np.array([0,  half_gimbal, 0]))
        rotor_w.append(lc + R_i @ np.array([0, -half_gimbal, 0]))
        p_fk = p_fk + R_i @ np.array([L, 0, 0])
        joints_w.append(p_fk.copy())
    rotor_w  = np.array(rotor_w)
    joints_w = np.array(joints_w)
    r_com    = np.mean(rotor_w, axis=0)
    rotor_body  = (R_body.T @ (rotor_w  - r_com).T).T
    joints_body = (R_body.T @ (joints_w - r_com).T).T
    return rotor_body, joints_body


# Fallback FK for morphing trajectory and simulation mode
def forward_kinematics(q, L):
    p_fk, R = np.zeros(3), np.eye(3)
    rotor_positions, p_joints = [], [p_fk.copy()]
    for i in range(4):
        lc = p_fk + R @ np.array([L/2, 0, 0])
        rotor_positions.append(lc + R @ np.array([0,  half_gimbal, 0]))
        rotor_positions.append(lc + R @ np.array([0, -half_gimbal, 0]))
        p_fk = p_fk + R @ np.array([L, 0, 0])
        p_joints.append(p_fk.copy())
        if i < 3:
            pitch, yaw = q[i]
            R = R @ Rz(yaw) @ Ry(pitch)
    rotor_positions = np.array(rotor_positions)
    r_com = np.mean(rotor_positions, axis=0)
    return rotor_positions - r_com, np.array(p_joints) - r_com

# =============================================================================
#  ALLOCATOR
# =============================================================================
class DracarysAllocator:
    def __init__(self):
        self.f     = cp.Variable(8)
        self.u_des = cp.Parameter(6)
        self.W     = cp.Parameter((6, 8))

    def solve(self, W_val, u_des_val):
        self.W.value     = W_val
        self.u_des.value = u_des_val
        prob = cp.Problem(
            cp.Minimize(cp.sum_squares(self.W @ self.f - self.u_des)),
            [self.f >= 0, self.f <= 1.0]   # normalised 0–1
        )
        prob.solve(solver=cp.OSQP, warm_starting=True)
        return self.f.value if self.f.value is not None else np.zeros(8)

# =============================================================================
#  JOINT ANGLE CONFIGS
# =============================================================================
# Quad: each joint +90° yaw → square spiral top-view
q_quad = np.array([[0, np.pi/2],
                   [0, np.pi/2],
                   [0, np.pi/2]])
# Linear: fully extended
q_linear = np.zeros((3, 2))

# =============================================================================
#  SIMULATION / FLIGHT STATE
# =============================================================================
p      = np.array([0.0, 0.0, 1.5])
v      = np.zeros(3)
R_body = np.eye(3)
omega  = np.zeros(3)
I_body = np.diag([2.0, 2.0, 2.0])
R_des  = np.eye(3)

# PID
Kp_z, Ki_z, Kd_z = 20.0, 2.0, 12.0
z_int   = [0.0]
z_prev  = [p[2]]   # must match initial p[2] exactly so z_derr=0 on first tick
z_target = [1.5]
K_R     = 10.0
k_omega = 55.0

# Joystick
joystick = {'left': np.zeros(2), 'active': False}

# Morphing state machine
# 'quad', 'to_linear', 'linear', 'to_quad'
morph_state    = ['quad']
morph_progress = [0.0]     # 0.0 → 1.0
MORPH_DURATION = 3.0       # seconds

allocator = DracarysAllocator()

hist = {
    'p': [], 'joints': [], 'rotors': [],
    'omega': [], 'time': [], 'di': [], 'alpha': [],
    'gimbal_angles': []
}

sim_step = [0]
total_time = 300.0
steps = int(total_time / dt)

# Hardware mode flag
HARDWARE_MODE = False   # set True when Pico boards are connected

# =============================================================================
#  NETWORK THREADS
# =============================================================================
def imu_receiver_thread():
    """Listens for JSON IMU packets from all 4 Pico W boards.

    Expected JSON format from each Pico:
        {
          "id":         0,
          "quat":       [w, x, y, z],
          "gyro":       [gx, gy, gz],   # rad/s, body frame
          "distance":   1.23,            # metres; -1.0 if no ultrasonic on this board
          "calibrated": true
        }
    """
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((LAPTOP_IP, UDP_PORT))
    sock.settimeout(0.1)
    print("[RX] IMU receiver started (JSON mode)")
    while True:
        try:
            data, addr = sock.recvfrom(IMU_BUFSIZE)
            msg = json.loads(data.decode())

            lid  = int(msg["id"])
            quat = msg["quat"]          # [w, x, y, z]
            gyro = msg["gyro"]          # [gx, gy, gz] rad/s
            dist = float(msg.get("distance",   -1.0))
            cal  = bool(msg.get("calibrated",  False))

            if 0 <= lid < 4:
                q_arr = np.array(quat, dtype=float)
                g_arr = np.array(gyro, dtype=float)

                with imu_lock:
                    imu_quats[lid]     = q_arr
                    imu_fresh[lid]     = True
                    imu_calibrated[lid] = cal

                    # Altitude — only from the designated sensor board
                    if lid == ULTRASONIC_LINK and dist > 0.0:
                        z_ultrasonic[0]  = dist
                        z_ultra_fresh[0] = True

                    # Body attitude + omega — directly from Link 0 IMU
                    if lid == MAIN_IMU_LINK:
                        hw_R_body[0] = quat_to_R(q_arr)
                        hw_omega[0]  = g_arr   # rad/s, body frame, direct from gyro

        except socket.timeout:
            pass
        except (json.JSONDecodeError, KeyError, ValueError) as e:
            print(f"[RX] Bad packet: {e}")
        except Exception as e:
            print(f"[RX] Error: {e}")


def command_sender_thread():
    """Sends full command packets to each Pico W at ~100 Hz.
    Each packet contains:
      thrust_a, thrust_b   — motor normalised thrust  (0–1)
      gimbal_roll, gimbal_pitch — gimbal servo angles  (degrees)
      joint_yaw            — joint servo angle         (degrees, link 3 ignores it)
    """
    socks = {}
    for lid, ip in PICO_IPS.items():
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        socks[lid] = (s, (ip, UDP_PORT))
    print("[TX] Command sender started")
    while True:
        with cmd_lock:
            t_cmds = motor_cmds.copy()
            g_cmds = gimbal_cmds.copy()    # (4,2) degrees
            j_cmds = joint_cmds.copy()     # (3,)  degrees
        for lid in range(4):
            s, addr = socks[lid]
            ta  = float(np.clip(t_cmds[2*lid],   0., 1.))
            tb  = float(np.clip(t_cmds[2*lid+1], 0., 1.))
            gr  = float(np.clip(g_cmds[lid, 0], -90., 90.))   # gimbal roll  (deg)
            gp  = float(np.clip(g_cmds[lid, 1], -90., 90.))   # gimbal pitch (deg)
            jy  = float(np.clip(j_cmds[lid],    -90., 90.)) if lid < 3 else 0.0
            pkt = struct.pack(CMD_FMT, lid, ta, tb, gr, gp, jy)
            try:
                s.sendto(pkt, addr)
            except Exception:
                pass
        time.sleep(0.01)   # 100 Hz

# =============================================================================
#  GET LINK ROTATION MATRICES
#  Returns list of 4 world-frame rotation matrices from IMU data (hardware)
#  or from joint-angle FK (simulation).
# =============================================================================
def get_link_rotations(q_current):
    if HARDWARE_MODE:
        # R_links[0] == R_body by definition (Link 1 is the base link, no joint before it).
        # hw_R_body[0] was already converted from imu_quats[0] in the receiver thread,
        # so reuse it directly instead of converting again.
        # Links 1-3 are converted from their own IMU quaternions.
        with imu_lock:
            R0    = hw_R_body[0].copy()          # same matrix as R_body — no double conversion
            quats = [imu_quats[i].copy() for i in range(1, 4)]
        R_links = [R0] + [quat_to_R(q) for q in quats]
        return R_links
    else:
        # Simulation: default to quad shape (q_square) as that is the
        # hardware startup assumption. q_current handles morphing transitions.
        R = R_body.copy()
        R_links = []
        for i in range(4):
            R_links.append(R.copy())
            if i < 3:
                pitch, yaw = q_current[i]
                R = R @ Rz(yaw) @ Ry(pitch)
        # Add 0.3° noise per link to simulate IMU measurement error
        noisy = []
        for Ri in R_links:
            dv = np.random.normal(0, np.deg2rad(0.3), 3)
            sk = np.array([[ 0,    -dv[2], dv[1]],
                           [ dv[2], 0,    -dv[0]],
                           [-dv[1], dv[0], 0    ]])
            Rn = Ri @ (np.eye(3) + sk)
            U, _, Vt = np.linalg.svd(Rn)
            noisy.append(U @ Vt)
        return noisy

# =============================================================================
#  MORPHING TRAJECTORY
# =============================================================================
def get_current_q():
    state = morph_state[0]
    prog  = morph_progress[0]
    if state == 'quad':
        return q_quad.copy()
    elif state == 'linear':
        return q_linear.copy()
    elif state == 'to_linear':
        return (1 - prog) * q_quad + prog * q_linear
    else:  # to_quad
        return (1 - prog) * q_linear + prog * q_quad


def update_morph():
    state = morph_state[0]
    if state in ('to_linear', 'to_quad'):
        morph_progress[0] = min(1.0, morph_progress[0] + dt / MORPH_DURATION)
        if morph_progress[0] >= 1.0:
            morph_state[0]    = 'linear' if state == 'to_linear' else 'quad'
            morph_progress[0] = 0.0

# =============================================================================
#  CONTROL TICK
# =============================================================================
def sim_tick():
    global motor_cmds

    t = sim_step[0] * dt
    sim_step[0] += 1

    update_morph()
    q = get_current_q()

    # Lateral force from joystick
    # Apply deadzone + quadratic curve so small deflections stay gentle.
    # |input| < 0.12 → zero (deadzone), then quadratic ramp to MAX_FXY.
    lx_raw, ly_raw = joystick['left']
    def _joy_scale(v, dead=0.12):
        mag = abs(v)
        if mag < dead:
            return 0.0
        scaled = (mag - dead) / (1.0 - dead)   # remap to 0–1 after deadzone
        return np.sign(v) * scaled**2            # quadratic: gentle near centre
    lx = _joy_scale(lx_raw)
    ly = _joy_scale(ly_raw)
    yaw_now  = np.arctan2(R_body[1,0], R_body[0,0])
    F_lateral = Rz(yaw_now) @ np.array([lx*MAX_FXY, ly*MAX_FXY, 0.])

    # Altitude PID
    # In hardware mode: use real ultrasonic reading as the z measurement.
    # In sim mode: use the simulated p[2].
    # A simple first-order low-pass filter (α=0.15) smooths sensor noise
    # before feeding the PID — ultrasonic sensors can be noisy at ~100 Hz.
    if HARDWARE_MODE:
        with imu_lock:
            z_raw   = z_ultrasonic[0]
            is_new  = z_ultra_fresh[0]
            z_ultra_fresh[0] = False   # consume the flag
        if z_raw > 0.0:
            # Low-pass filter: z_filt = α*z_raw + (1-α)*z_prev
            alpha   = 0.15
            z_filt  = alpha * z_raw + (1.0 - alpha) * z_prev[0]
        else:
            z_filt  = z_prev[0]   # sensor not ready — hold last value
    else:
        z_filt = p[2]             # simulation: ground truth

    z_err     = z_target[0] - z_filt
    z_int[0]  = np.clip(z_int[0] + z_err*dt, -5., 5.)
    z_derr    = (z_filt - z_prev[0]) / dt
    z_prev[0] = z_filt
    Fz = M_total*g + Kp_z*z_err + Ki_z*z_int[0] - Kd_z*z_derr
    Fz = np.clip(Fz, 0., 80.)

    F_world_des = F_lateral + np.array([0., 0., Fz])
    F_body_des  = R_body.T @ F_world_des

    # Link orientations (IMU or simulated)
    R_links = get_link_rotations(q)

    # FK
    r_prime, p_joints_body = forward_kinematics_imu(R_links, R_body, L)

    # Gimbal IK
    gimbal_angles, d_body_list = compute_gimbal_directions_imu(
        R_links, R_body, F_body_des, limit_deg=45)

    # Wrench matrix
    W_val = np.zeros((6, 8))
    for j in range(4):
        d = d_body_list[j]
        W_val[:3, 2*j]   = d;  W_val[:3, 2*j+1] = d
        W_val[3:, 2*j]   = np.cross(r_prime[2*j],   d)
        W_val[3:, 2*j+1] = np.cross(r_prime[2*j+1], d)

    # Attitude control
    e_R   = 0.5 * vee(R_des.T @ R_body - R_body.T @ R_des)
    tau_d = -k_omega * omega - K_R * e_R
    u_des = np.concatenate([F_body_des, tau_d])

    # Solve allocation
    # u_des is in Newtons; W_val @ f gives normalised force (f in [0,1]).
    # Divide u_des by MAX_THRUST_N so both sides are in the same units.
    f_cmd = allocator.solve(W_val, u_des / MAX_THRUST_N)   # normalised 0–1
    print(f"f_cmd: {f_cmd}")
    # ── Send to hardware ──────────────────────────────────────────────────────
    if HARDWARE_MODE:
        # Convert gimbal angles from radians to degrees for servo commands
        g_deg = np.array([[np.rad2deg(r), np.rad2deg(pi)]
                           for r, pi in gimbal_angles])   # (4,2) degrees

        # Joint angles from current morphing trajectory (radians → degrees)
        # Only the yaw DOF (index 1 of each joint) drives the joint servo
        j_deg = np.array([np.rad2deg(q[j, 1]) for j in range(3)])  # (3,) degrees

        with cmd_lock:
            motor_cmds[:]   = f_cmd
            gimbal_cmds[:]  = g_deg
            joint_cmds[:]   = j_deg
    # ─────────────────────────────────────────────────────────────────────────

    # ── Physics / state update ───────────────────────────────────────────────
    # Hardware mode: R_body and omega come from real IMU (Link 0).
    #                p[2] (altitude) comes from ultrasonic.
    #                p[0], p[1] (XY) remain simulated — add GPS/mocap later.
    # Sim mode:      full physics integration as before.
    if HARDWARE_MODE:
        with imu_lock:
            # hw_R_body[0] came from Link 0 IMU = body frame IMU.
            # R_links[0] in get_link_rotations() reuses this same matrix —
            # so R_body and R_links[0] are guaranteed identical, no drift.
            R_body[:]  = hw_R_body[0].copy()
            omega[:]   = hw_omega[0].copy()   # rad/s, body frame, direct from gyro
            z_real     = z_ultrasonic[0]

        # Update p[2] from ultrasonic (already low-pass filtered in PID section)
        if z_real > 0.0:
            p[2] = z_prev[0]   # z_prev holds the filtered altitude from PID above

        # XY: integrate from simulated lateral force (best effort without GPS)
        noise_mean = np.zeros(8)
        f_actual   = np.clip(f_cmd, 0, 1)
        ach_wrench = W_val @ (f_actual * MAX_THRUST_N)
        F_world    = R_body @ ach_wrench[:3] + np.array([0, 0, -M_total*g])
        v.__iadd__((F_world / M_total) * dt)
        p[0] += v[0] * dt
        p[1] += v[1] * dt
        p[2]  = max(0., p[2])

        alpha_body = np.linalg.inv(I_body) @ ach_wrench[3:]   # for telemetry only

    else:
        # Full simulation physics
        noise_mean = np.array([1, -2, 0, -2, 0, -2, 0, 1]) * 0.02     # bias to simulate imperfect calibration and slight thrust differences between motors
        f_actual   = np.clip(f_cmd + np.random.normal(noise_mean, thrust_noise_std/MAX_THRUST_N, 8), 0, 1)

        ach_wrench = W_val @ (f_actual * MAX_THRUST_N)
        alpha_body = np.linalg.inv(I_body) @ ach_wrench[3:]
        F_world    = R_body @ ach_wrench[:3] + np.array([0, 0, -M_total*g])

        v.__iadd__((F_world / M_total) * dt)
        p.__iadd__(v * dt)
        p[2] = max(0., p[2])
        omega.__iadd__(alpha_body * dt)

        skew = np.array([[0,-omega[2],omega[1]],[omega[2],0,-omega[0]],[-omega[1],omega[0],0]])
        R_body[:] = R_body @ (np.eye(3) + dt*skew)

    d_i_mean = np.mean(np.array(d_body_list), axis=0)

    hist['p'].append(p.copy())
    hist['joints'].append(p + (R_body @ p_joints_body.T).T)
    hist['omega'].append(omega.copy())
    hist['time'].append(t)
    hist['di'].append(d_i_mean.copy())
    hist['alpha'].append(alpha_body.copy())
    hist['rotors'].append(p + (R_body @ r_prime.T).T)
    hist['gimbal_angles'].append([(np.rad2deg(r), np.rad2deg(pi))
                                   for r,pi in gimbal_angles])


# Single pre-tick to populate history arrays — don't let physics drift before display
sim_tick()

# =============================================================================
#  FIGURE
# =============================================================================
BG, FG, ACC = '#0a0a0f', '#e0d5c5', '#ff6b35'
GREEN, BLUE, GOLD = '#a8e6a3', '#44aaff', '#f0c040'

fig = plt.figure(figsize=(26, 12), facecolor=BG)
fig.suptitle('DRACARYS  ·  Hardware Controller  ·  WiFi / Pico W',
             color=FG, fontsize=15, fontweight='bold', y=0.98)

gs = gridspec.GridSpec(4, 6, figure=fig,
                       left=0.03, right=0.98,
                       top=0.93, bottom=0.10,
                       wspace=0.38, hspace=0.55)

ax3d  = fig.add_subplot(gs[:, :2], projection='3d')
ax_om = fig.add_subplot(gs[0, 2])
ax_di = fig.add_subplot(gs[1, 2])
ax_al = fig.add_subplot(gs[2, 2])
ax_gt = fig.add_subplot(gs[:2, 3])    # gimbal table
ax_joy= fig.add_subplot(gs[2:, 4:])   # joystick

# Morph button axes  (bottom of col 3)
ax_btn_q2l = fig.add_axes([0.535, 0.34, 0.09, 0.055])   # Quad→Linear
ax_btn_l2q = fig.add_axes([0.535, 0.27, 0.09, 0.055])   # Linear→Quad
ax_status_morph = fig.add_axes([0.535, 0.20, 0.09, 0.055])  # morph status display

# Hardware toggle button
ax_btn_hw = fig.add_axes([0.535, 0.12, 0.09, 0.055])

# ── 3D ───────────────────────────────────────────────────────────────────────
ax3d.set_facecolor(BG)
ax3d.tick_params(colors=FG, labelsize=7)
for attr in ['set_xlabel','set_ylabel','set_zlabel']:
    getattr(ax3d, attr)(attr[-7], color=FG)
ax3d.set_xlim(-AXIS_LIM, AXIS_LIM)
ax3d.set_ylim(-AXIS_LIM, AXIS_LIM)
ax3d.set_zlim(0, 3.5)
ax3d.set_title('3D View', color=FG, fontsize=9)

link_line,   = ax3d.plot([], [], [], '-o', lw=4,  color=FG)
com_traj,    = ax3d.plot([], [], [], '--', lw=1,  color=ACC, alpha=0.4)
gimbal_lines = [ax3d.plot([], [], [], lw=3,   color=ACC)[0]  for _ in range(4)]
motor_discs  = [ax3d.plot([], [], [], lw=1.5, color=BLUE)[0] for _ in range(8)]
motor_pts    = ax3d.scatter([], [], [], s=60, c=BLUE, zorder=5)
status_text  = ax3d.text2D(0.02, 0.97, '', transform=ax3d.transAxes,
                            color=ACC, fontsize=8, va='top')

# ── Telemetry ────────────────────────────────────────────────────────────────
def _style(ax):
    ax.set_facecolor('#12121a')
    ax.tick_params(colors=FG, labelsize=7)
    for sp in ax.spines.values(): sp.set_color('#333')

def setup_telem(ax, title, ylim, labels, colors):
    _style(ax)
    ax.set_title(title, color=FG, fontsize=8)
    ax.set_xlim(0, 30); ax.set_ylim(*ylim)
    ax.axhline(0, color='#333', lw=0.5)
    lines = [ax.plot([], [], color=c, label=l, lw=1.2)[0] for l,c in zip(labels,colors)]
    ax.legend(fontsize=6, loc='upper right', labelcolor=FG,
              facecolor='#12121a', edgecolor='#333')
    return lines

l_om = setup_telem(ax_om, 'Angular Velocity (rad/s)',   (-0.6, 0.6),
                   ['Wx','Wy','Wz'], [ACC, BLUE, GREEN])
l_di = setup_telem(ax_di, 'Thrust Direction d_i (mean)',(-0.2, 1.1),
                   ['dx','dy','dz'], [ACC, BLUE, GREEN])
l_al = setup_telem(ax_al, 'Angular Accel (rad/s²)',     (-2.5, 2.5),
                   ['ax','ay','az'], [ACC, BLUE, GREEN])

# ── Gimbal table ─────────────────────────────────────────────────────────────
GIMBAL_COLORS = [ACC, BLUE, GREEN, GOLD]
ax_gt.set_facecolor('#0d0d14')
ax_gt.set_xlim(0,1); ax_gt.set_ylim(0,1)
ax_gt.axis('off')
ax_gt.set_title('Gimbal Angles  (Roll / Pitch)  [°]', color=FG, fontsize=9, pad=6)
ax_gt.text(0.05, 0.93, 'Link',  color='#888', fontsize=8, fontweight='bold', transform=ax_gt.transAxes)
ax_gt.text(0.40, 0.93, 'Roll',  color='#888', fontsize=8, fontweight='bold', transform=ax_gt.transAxes)
ax_gt.text(0.67, 0.93, 'Pitch', color='#888', fontsize=8, fontweight='bold', transform=ax_gt.transAxes)
ax_gt.axhline(0.90, color='#333', lw=0.8, xmin=0.02, xmax=0.98)

ROW_Y = [0.74, 0.54, 0.34, 0.14]
gimbal_roll_texts, gimbal_pitch_texts = [], []
for k in range(4):
    y = ROW_Y[k]; c = GIMBAL_COLORS[k]
    ax_gt.text(0.05, y, f'  L{k+1}', color=c, fontsize=10, fontweight='bold',
               transform=ax_gt.transAxes, va='center')
    for xb in [0.36, 0.63]:
        ax_gt.add_patch(plt.Rectangle((xb, y-0.08), 0.28, 0.16,
                        transform=ax_gt.transAxes, color='#1a1a28', zorder=0))
    rt = ax_gt.text(0.38, y, '  0.00°', color=FG, fontsize=11,
                    fontfamily='monospace', fontweight='bold',
                    transform=ax_gt.transAxes, va='center')
    pt = ax_gt.text(0.65, y, '  0.00°', color=FG, fontsize=11,
                    fontfamily='monospace', fontweight='bold',
                    transform=ax_gt.transAxes, va='center')
    gimbal_roll_texts.append(rt)
    gimbal_pitch_texts.append(pt)
ax_gt.text(0.5, 0.02, 'Limit ±45°', color='#556', fontsize=7,
           ha='center', transform=ax_gt.transAxes)

# ── Morph buttons ────────────────────────────────────────────────────────────
btn_q2l = Button(ax_btn_q2l, '▶  Quad → Linear',
                 color='#1a1a2e', hovercolor='#2a2a4e')
btn_l2q = Button(ax_btn_l2q, '◀  Linear → Quad',
                 color='#1a2e1a', hovercolor='#2a4e2a')
btn_hw  = Button(ax_btn_hw,  '⚡ SIM MODE',
                 color='#2e1a1a', hovercolor='#4e2a2a')

for btn in [btn_q2l, btn_l2q, btn_hw]:
    btn.label.set_color(FG)
    btn.label.set_fontsize(8)

# Morph progress display (text-based bar)
ax_status_morph.set_facecolor('#0d0d14')
ax_status_morph.axis('off')
morph_status_txt = ax_status_morph.text(
    0.5, 0.5, 'Shape: QUAD', color=GREEN,
    fontsize=9, fontweight='bold', ha='center', va='center',
    transform=ax_status_morph.transAxes)

# Morph progress bar
ax_morph_bar = fig.add_axes([0.535, 0.16, 0.09, 0.016])
ax_morph_bar.set_facecolor('#12121a')
ax_morph_bar.set_xlim(0,1); ax_morph_bar.set_ylim(0,1)
ax_morph_bar.axis('off')
morph_bar_fill, = ax_morph_bar.fill([0,0,0,0],[0,1,1,0], color=GREEN, alpha=0.7)
ax_morph_bar.add_patch(plt.Rectangle((0,0),1,1, fill=False, ec='#333', lw=1))

# Button callbacks
def on_quad_to_linear(event):
    if morph_state[0] == 'quad':
        morph_state[0]    = 'to_linear'
        morph_progress[0] = 0.0

def on_linear_to_quad(event):
    if morph_state[0] == 'linear':
        morph_state[0]    = 'to_quad'
        morph_progress[0] = 0.0

def on_hw_toggle(event):
    global HARDWARE_MODE
    HARDWARE_MODE = not HARDWARE_MODE
    if HARDWARE_MODE:
        btn_hw.label.set_text('⚡ HW MODE')
        ax_btn_hw.set_facecolor('#1a2e1a')
        # Start network threads
        threading.Thread(target=imu_receiver_thread,  daemon=True).start()
        threading.Thread(target=command_sender_thread, daemon=True).start()
        print("[HW] Hardware mode enabled — network threads started")
    else:
        btn_hw.label.set_text('⚡ SIM MODE')
        ax_btn_hw.set_facecolor('#2e1a1a')

btn_q2l.on_clicked(on_quad_to_linear)
btn_l2q.on_clicked(on_linear_to_quad)
btn_hw.on_clicked(on_hw_toggle)

# ── Joystick ─────────────────────────────────────────────────────────────────
ax_joy.set_facecolor('#0d0d14')
ax_joy.set_xlim(-1.15, 1.15); ax_joy.set_ylim(-1.15, 1.15)
ax_joy.set_aspect('equal')
ax_joy.set_title('LEFT  ·  Fx / Fy  (lateral)', color=FG, fontsize=8)
ax_joy.tick_params(left=False, bottom=False, labelleft=False, labelbottom=False)
for sp in ax_joy.spines.values(): sp.set_color('#1e1e2e')
for r in [0.5, 1.0]:
    ax_joy.add_patch(plt.Circle((0,0), r, fill=False, color='#1e2e3a', lw=1))
ax_joy.axhline(0, color='#1e2e3a', lw=0.7)
ax_joy.axvline(0, color='#1e2e3a', lw=0.7)
ax_joy.add_patch(plt.Circle((0,0), 1., fill=False, color='#334', lw=2))
ax_joy.text( 0.02,  1.08, '+Fx (fwd)',  color='#888', fontsize=6, ha='center')
ax_joy.text( 0.02, -1.12, '-Fx (back)', color='#888', fontsize=6, ha='center')
ax_joy.text( 1.05,  0,    '+Fy',        color='#888', fontsize=6, ha='left')
ax_joy.text(-1.12,  0,    '-Fy',        color='#888', fontsize=6, ha='right')
nub, = ax_joy.plot([0], [0], 'o', ms=22, color=ACC, alpha=0.9, zorder=5)

# ── Altitude slider ───────────────────────────────────────────────────────────
ax_slider = fig.add_axes([0.25, 0.036, 0.50, 0.022])
ax_slider.set_facecolor('#12121a')
slider = Slider(ax_slider, 'z target (m)', 0.3, 3.5,
                valinit=1.5, color=GREEN, track_color='#1e1e2e')
slider.label.set_color(FG); slider.valtext.set_color(FG)
fig.text(0.255, 0.063, '0.3 m', color='#667', fontsize=7, ha='left')
fig.text(0.745, 0.063, '3.5 m', color='#667', fontsize=7, ha='right')
fig.text(0.500, 0.064, 'Altitude setpoint  —  PID holds drone at this height',
         color='#888', fontsize=7, ha='center')

def on_slider(val):
    z_target[0] = val
    z_int[0] = 0.0
slider.on_changed(on_slider)

# ── Input handlers ────────────────────────────────────────────────────────────
def _joy_xy(event):
    if event.inaxes == ax_joy and event.xdata is not None:
        x = np.clip(event.xdata, -1, 1)
        y = np.clip(event.ydata, -1, 1)
        r = np.hypot(x, y)
        if r > 1.: x, y = x/r, y/r
        return x, y
    return None, None

def on_press(event):
    x, y = _joy_xy(event)
    if x is not None:
        joystick['active'] = True
        joystick['left'][:] = [x, y]

def on_motion(event):
    if joystick['active']:
        x, y = _joy_xy(event)
        if x is not None:
            joystick['left'][:] = [x, y]

def on_release(event):
    joystick['active'] = False
    joystick['left'][:] = [0, 0]

fig.canvas.mpl_connect('button_press_event',   on_press)
fig.canvas.mpl_connect('motion_notify_event',  on_motion)
fig.canvas.mpl_connect('button_release_event', on_release)

kb = {k: 0 for k in ['w','a','s','d']}
def on_key_press(e):
    k = (e.key or '').lower()
    if k in kb: kb[k] = 1
def on_key_release(e):
    k = (e.key or '').lower()
    if k in kb: kb[k] = 0
fig.canvas.mpl_connect('key_press_event',   on_key_press)
fig.canvas.mpl_connect('key_release_event', on_key_release)

# =============================================================================
#  ANIMATION
# =============================================================================
SKIP = 3

def _angle_color(deg, limit=45.):
    frac = min(abs(deg)/limit, 1.)
    if frac < 0.6:  return GREEN
    elif frac < 0.85: return GOLD
    else: return ACC

MORPH_STATE_COLORS = {
    'quad':      GREEN,
    'to_linear': GOLD,
    'linear':    BLUE,
    'to_quad':   GOLD,
}
MORPH_STATE_LABELS = {
    'quad':      'Shape: QUAD ■',
    'to_linear': 'Morphing → Linear',
    'linear':    'Shape: LINEAR ─',
    'to_quad':   'Morphing → Quad',
}

def update(frame):
    for _ in range(SKIP):
        if sim_step[0] >= steps:
            return
        if not joystick['active']:
            joystick['left'][0] = float(kb['d'] - kb['a'])
            joystick['left'][1] = float(kb['w'] - kb['s'])
        sim_tick()

    lx, ly = joystick['left']
    nub.set_data([lx], [ly])

    idx    = len(hist['p']) - 1
    joints = hist['joints'][idx]
    rotors = hist['rotors'][idx]

    link_line.set_data(joints[:,0], joints[:,1])
    link_line.set_3d_properties(joints[:,2])
    motor_pts._offsets3d = (rotors[:,0], rotors[:,1], rotors[:,2])

    traj = np.array(hist['p'])
    tail = traj[max(0, len(traj)-400):]
    com_traj.set_data(tail[:,0], tail[:,1])
    com_traj.set_3d_properties(tail[:,2])

    for j in range(4):
        m1, m2 = rotors[2*j], rotors[2*j+1]
        gimbal_lines[j].set_data([m1[0],m2[0]], [m1[1],m2[1]])
        gimbal_lines[j].set_3d_properties([m1[2],m2[2]])

    theta = np.linspace(0, 2*np.pi, 20)
    dr = 0.05
    for j in range(8):
        cx,cy,cz = rotors[j]
        motor_discs[j].set_data(cx+dr*np.cos(theta), cy+dr*np.sin(theta))
        motor_discs[j].set_3d_properties(np.full_like(theta, cz))

    t_arr = np.array(hist['time'])
    t_now = t_arr[-1]
    mask  = t_arr >= max(0, t_now-30)
    t_w   = t_arr[mask]
    for ax in [ax_om, ax_di, ax_al]:
        ax.set_xlim(max(0, t_now-30), max(30, t_now))
    for k, arr in enumerate([np.array(hist['omega'])[mask],
                              np.array(hist['di'])[mask],
                              np.array(hist['alpha'])[mask]]):
        for c, col in enumerate(arr.T):
            [l_om, l_di, l_al][k][c].set_data(t_w, col)

    # Gimbal readouts
    g_angles = hist['gimbal_angles'][idx]
    for k in range(4):
        rd, pd = g_angles[k]
        gimbal_roll_texts[k].set_text(f'{rd:+7.2f}°')
        gimbal_roll_texts[k].set_color(_angle_color(rd))
        gimbal_pitch_texts[k].set_text(f'{pd:+7.2f}°')
        gimbal_pitch_texts[k].set_color(_angle_color(pd))

    # Morph status
    state = morph_state[0]
    prog  = morph_progress[0]
    morph_status_txt.set_text(MORPH_STATE_LABELS[state])
    morph_status_txt.set_color(MORPH_STATE_COLORS[state])
    # Progress bar
    morph_bar_fill.set_xy([[0,0],[prog,0],[prog,1],[0,1]])
    morph_bar_fill.set_color(MORPH_STATE_COLORS[state])

    # Enable/disable buttons based on state
    btn_q2l.set_active(state == 'quad')
    btn_l2q.set_active(state == 'linear')
    ax_btn_q2l.set_facecolor('#1a1a2e' if state=='quad'    else '#111118')
    ax_btn_l2q.set_facecolor('#1a2e1a' if state=='linear'  else '#111118')

    hw_str = f'{"⚡ HW MODE" if HARDWARE_MODE else "⚡ SIM MODE"}'
    imu_ok  = sum(imu_fresh)      if HARDWARE_MODE else 4
    cal_ok  = sum(imu_calibrated) if HARDWARE_MODE else 4
    # Show ultrasonic reading if available, otherwise simulated z
    if HARDWARE_MODE:
        with imu_lock:
            z_disp = z_ultrasonic[0]
        z_src = f'z_ultra={z_disp:.3f}m' if z_disp > 0 else 'z_ultra=---'
    else:
        z_disp = p[2]
        z_src  = f'z_sim={z_disp:.3f}m'
    status_text.set_text(
        f'p=({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f})\n'
        f'z_tgt={z_target[0]:.2f} m   z_err={z_target[0]-z_prev[0]:+.3f} m\n'
        f'{z_src}\n'
        f'Fx={lx*MAX_FXY:+.1f} N  Fy={ly*MAX_FXY:+.1f} N\n'
        f'|ω|={np.linalg.norm(omega):.3f} rad/s  {hw_str}\n'
        f'IMU:{imu_ok}/4  CAL:{cal_ok}/4'
    )

    return (link_line, com_traj, motor_pts,
            *gimbal_lines, *motor_discs, nub,
            *l_om, *l_di, *l_al,
            *gimbal_roll_texts, *gimbal_pitch_texts,
            status_text, morph_status_txt)


ani = FuncAnimation(fig, update,
                    frames=range(0, steps//SKIP),
                    interval=30, blit=False)

fig.text(0.50, 0.005,
         '🖱 Joystick = lateral Fx/Fy  |  ⌨ WASD  |  Slider = altitude  |  '
         '⚡ Toggle HW mode  |  Morph buttons active only in stable shape',
         color='#556', fontsize=8, ha='center')

plt.show()