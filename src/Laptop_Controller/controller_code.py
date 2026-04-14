# =============================================================================
#  TEAM DRACARYS — Laptop Controller  (2-LINK VERSION)
#  Platform  : Laptop / PC  (Python 3.10+)
#  Role      : Master controller. Connects to 2 ESP32 boards over UDP/WiFi.
#              Runs a cascaded PID + convex wrench allocator in simulation,
#              with a hardware mode that streams real commands to the ESPs and
#              reads back IMU quaternions + ultrasonic distance.
#              Renders a live Matplotlib dashboard (3-D view, telemetry plots,
#              gimbal table, ESC bars, joystick pad, altitude/ESC sliders).
#  Modifications : Dual-link kinematic model, per-motor ESC calibration
#                  (Skywalker 40A quadratic fit), SO(3) cascaded attitude
#                  controller, CVXPY wrench allocator, morphing shape support
#                  (bent ↔ linear), ultrasonic altitude feedback, detailed
#                  file-based logging.
# =============================================================================

import numpy as np
import cvxpy as cp
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import matplotlib.patches as mpatches
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Slider, Button
import socket
import json
import threading
import time
import os
from scipy.spatial.transform import Rotation

# =============================================================================
#  NETWORK CONFIG  (2 Picos)
# =============================================================================
PICO_IPS = {
    0: "10.201.212.129",   # Link 0 (base)
    1: "10.201.212.180",   # Link 1
}

TCP_PORT = 12345
ULTRASONIC_LINK = 1   # Link 1 — closest to CoM

# =============================================================================
#  PHYSICAL CONSTANTS
# =============================================================================
L                = 0.45
gimbal_L         = 0.18
half_gimbal      = gimbal_L / 2
half_gimbal_left  = 0.075       # Ultrasonic sensor side 
half_gimbal_right = 0.1

link_mass        = 1.1
M_total          = 2 * link_mass          # 2 links
g                = 9.81
dt               = 0.01
AXIS_LIM         = 1.2
thrust_noise_std = 0.0
MAX_FXY          = 8.0

# =============================================================================
#  PER-MOTOR THRUST ↔ ESC CONVERSION
#
#  Regression fitted as:  thrust [grams] = a·esc² + b·esc + c
#  where  esc = (PWM − 1000) / 1000  ∈ [0, 1]
#
#  Motor → ESC mapping:
#    motor_cmds[0]  →  ESC1   (Link 0, rotor +y)
#    motor_cmds[1]  →  ESC4   (Link 0, rotor −y)
#    motor_cmds[2]  →  ESC2   (Link 1, rotor +y)
#    motor_cmds[3]  →  ESC3   (Link 1, rotor −y)
# =============================================================================
_G_TO_N = 9.81 / 1000.0   # grams-force → Newtons

#  Calibration coefficients [grams], indexed by motor (0=ESC1,1=ESC4,2=ESC2,3=ESC3)
# FOR SKYWALKER 40A ESCs
_ESC_COEFFS_GF = [
    (275.54428, 749.83607, -63.45705),  # motor 2 → ESC2
    (275.54428, 749.83607, -63.45705),  # motor 3 → ESC3
    (275.54428, 749.83607, -63.45705),  # motor 0 → ESC1
    (275.54428, 749.83607, -63.45705),  # motor 1 → ESC4
]

# Convert to Newtons once at startup
_ESC_COEFFS = [
    tuple(x * _G_TO_N for x in triplet) for triplet in _ESC_COEFFS_GF
]
ESC_MIN  = 0.08             

# Per-motor max thrust [N] at esc = 1.0
_MAX_THRUST_PER_MOTOR = [a + b + c for a, b, c in _ESC_COEFFS]
_MIN_THRUST_PER_MOTOR = [
    a * ESC_MIN**2 + b * ESC_MIN + c for a, b, c in _ESC_COEFFS
]

# Conservative global ceiling for the allocator (most-constrained motor)
MAX_THRUST_N = min(_MAX_THRUST_PER_MOTOR)


def thrust_to_esc(thrust_N: float, motor_idx: int) -> float:
    """Invert the per-motor quadratic:  esc = f⁻¹(thrust_N).
    Returns a normalised ESC value in [0, 1]."""
    if thrust_N <= 0.0:
        return 0.0
    if thrust_N < _MIN_THRUST_PER_MOTOR[motor_idx]:
        return 0.0
    
    a, b, c = _ESC_COEFFS[motor_idx]
    thrust_N = min(thrust_N, _MAX_THRUST_PER_MOTOR[motor_idx])
    discriminant = b**2 - 4.0 * a * (c - thrust_N)
    if discriminant < 0:
        return 0.0
    esc = (-b + np.sqrt(discriminant)) / (2.0 * a)
    return float(np.clip(esc, ESC_MIN, 1.0))


def esc_to_thrust(esc: float, motor_idx: int) -> float:
    """Evaluate the per-motor quadratic:  thrust [N] = a·esc² + b·esc + c."""
    if esc < ESC_MIN:
        return 0.0
    a, b, c = _ESC_COEFFS[motor_idx]
    return a * esc**2 + b * esc + c

# =============================================================================
#  ESC THROTTLE LIMIT
# =============================================================================
esc_limit = [0.00]

# =============================================================================
#  SHARED STATE  (2 links)
# =============================================================================
imu_lock      = threading.Lock()
imu_quats     = [np.array([1.,0.,0.,0.])] * 2
imu_fresh     = [False] * 2
z_ultrasonic  = [-1.0]
z_ultra_fresh = [False]

# =============================================================================
#  IMU MOUNTING CORRECTION  (2 links)
# =============================================================================
IMU_YAW_DEG  = [0, 0]

IMU_AXIS_SIGN = [
    [-1, -1, 1],
    [-1, -1, 1],
]

_R_imu_corrects     = [None, None]
_R_imu_correct_lock = threading.Lock()

disconnect_flag = False

# =============================================================================
#  LOGGING
# =============================================================================
import datetime

_log_lock = threading.Lock()
_log_file = None
_log_path = None

def _open_log():
    global _log_file, _log_path
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    script_dir = os.path.dirname(os.path.abspath(__file__))
    _log_path  = os.path.join(script_dir, f"dracarys_log_{ts}.txt")
    _log_file  = open(_log_path, "w", buffering=1, encoding='utf-8')
    header = (
        "=" * 80 + "\n"
        f"  DRACARYS 2-LINK  —  Detailed Log  —  {ts}\n"
        "=" * 80 + "\n\n"
    )
    _log_file.write(header)
    print(f"[LOG] Writing to: {_log_path}")

def _log(msg: str):
    with _log_lock:
        if _log_file is not None:
            _log_file.write(msg + "\n")

def log_tick(t, z_desired, f_desired, f_actual, u_des, ach_wrench,
             W_val, gimbal_angles, v_z, esc_lim, esc_sent, mode="SIM"):
    lines = [
        f"── TICK  t={t:.4f}s  [{mode}] ──────────────────────────────────────",
        f"  z_desired      : {z_desired:.6f} m",
        f"  v_z            : {v_z:.6f} m/s",
        f"  esc_limit      : {esc_lim:.4f}",
        f"  wrench DESIRED : "
        f"Fx={u_des[0]:+8.4f}N   Fy={u_des[1]:+8.4f}N   Fz={u_des[2]:+8.4f}N  |"
        f"  tx={u_des[3]:+8.4f}Nm  ty={u_des[4]:+8.4f}Nm  tz={u_des[5]:+8.4f}Nm",
        f"  wrench ACHIEVED: "
        f"Fx={ach_wrench[0]:+8.4f}N   Fy={ach_wrench[1]:+8.4f}N   Fz={ach_wrench[2]:+8.4f}N  |"
        f"  tx={ach_wrench[3]:+8.4f}Nm  ty={ach_wrench[4]:+8.4f}Nm  tz={ach_wrench[5]:+8.4f}Nm",
    ]
    f_des_str    = "  ".join(f"M{i}:{f_desired[i]:.4f}" for i in range(4))
    f_actual_str = "  ".join(f"M{i}:{f_actual[i]:.4f}"  for i in range(4))
    lines.append(f"  f_desired (norm): {f_des_str}")
    lines.append(f"  f_actual  (clip): {f_actual_str}")
    for k, (r_rad, p_rad) in enumerate(gimbal_angles):
        lines.append(
            f"  gimbal L{k+1}      : roll={np.rad2deg(r_rad):+8.3f}°  "
            f"pitch={np.rad2deg(p_rad):+8.3f}°"
        )
    _log("\n".join(lines))
    for k, (e1, e2) in enumerate(esc_sent):
        lines.append(
            f"  ESC sent L{k+1}   : esc1={e1:.5f}  esc2={e2:.5f}"
            f"  (PWM1={1000 + e1*1000:.1f}  PWM2={1000 + e2*1000:.1f})"
        )
    _log("\n".join(lines))


def log_pico_tx(lid, cmd_dict):
    _log(f"  [TX → Pico {lid}] {json.dumps(cmd_dict)}")


def log_pico_rx(lid, msg_dict):
    quat = msg_dict.get("quat", [])
    gyro = msg_dict.get("gyro", [])
    dist = msg_dict.get("distance")
    cal  = msg_dict.get("calibrated")
    quat_str = "[" + ", ".join(f"{v:.5f}" for v in quat) + "]"
    gyro_str = "[" + ", ".join(f"{v:.4f}" for v in gyro) + "]"
    _log(
        f"  [RX <- Pico {lid}]  quat={quat_str}  "
        f"gyro={gyro_str}  dist={dist}  cal={cal}"
    )


_open_log()

# =============================================================================
#  ROTATION HELPERS
# =============================================================================
def Rx(phi):
    c, s = np.cos(phi), np.sin(phi)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]])

def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])

def Rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])

def vee(S):
    return np.array([S[2,1], S[0,2], S[1,0]])

def quat_to_R(q):
    return Rotation.from_quat([q[1],q[2],q[3],q[0]]).as_matrix()


def apply_yaw_offset(d_local, yaw_offset):
    R_yaw = Rz(yaw_offset)   # rotation about local z-axis
    return R_yaw.T @ d_local

def get_yaw_deg(R):
    return np.rad2deg(np.arctan2(R[1, 0], R[0, 0]))

# =============================================================================
#  PER-LINK IMU CORRECTION  (2 links)
# =============================================================================
def imu_corrected_R(q_arr, link_id):
    with _R_imu_correct_lock:
        if _R_imu_corrects[link_id] is None:
            yaw_rad = np.deg2rad(IMU_YAW_DEG[link_id])
            S       = np.diag(IMU_AXIS_SIGN[link_id]).astype(float)
            _R_imu_corrects[link_id] = Rz(yaw_rad) @ S
        R_corr = _R_imu_corrects[link_id].copy()
    
    R_imu = quat_to_R(q_arr)

     # ---- Quaternion → Euler ----
    r = Rotation.from_quat([q_arr[1], q_arr[2], q_arr[3], q_arr[0]])
    roll, pitch, yaw = r.as_euler('xyz', degrees=False)

    # ---- Add yaw offset (only link 1) ----
    if link_id == 1:
        yaw += np.deg2rad(0)

    # ---- Euler → Rotation ----
    r_new = Rotation.from_euler('xyz', [roll, pitch, yaw])
    R_imu = r_new.as_matrix()

    return R_imu @ R_corr

# =============================================================================
#  BODY ORIENTATION — Link 1 drives R_body and omega
# =============================================================================
BODY_IMU_LINK  = 1
hw_R_body      = [np.eye(3)]
hw_omega       = [np.zeros(3)]
imu_calibrated = [False] * 2
# =============================================================================
#  COMMANDS  (2 links → 4 motors)
# =============================================================================
cmd_lock    = threading.Lock()
motor_cmds  = np.zeros(4)           # 4 motors  [ESC1, ESC4, ESC2, ESC3]
gimbal_cmds = np.zeros((2, 2))      # 2 links
joint_cmds  = np.zeros((2, 2))

tcp_socks = {}
tcp_lock  = threading.Lock()

# =============================================================================
#  ABORT FLAG
# =============================================================================
abort_active = [False]

gimbal_actual = np.zeros((2, 2))   # kept for reset_gimbal_actual compatibility

def reset_gimbal_actual():
    gimbal_actual[:] = 0.0
    print("[GIMBAL] gimbal_actual reset to zero")


# =============================================================================
#  GIMBAL ANGLE COMPUTATION
# =============================================================================
def compute_gimbal_angles_for_di(d_i, limit_deg=45.0, eps=1e-8):
    d = np.asarray(d_i, dtype=float)
    n = np.linalg.norm(d)
    if n < eps:
        return 0.0, 0.0, np.array([0.,0.,1.])
    d /= n
    dx      = np.clip(d[0], -1.0, 1.0)
    pitch   = np.arcsin(dx)
    c_pitch = np.cos(pitch)
    roll    = 0.0 if abs(c_pitch) < eps else np.arctan2(-d[1], d[2])
    limit   = np.deg2rad(limit_deg)
    roll_c  = float(np.clip(roll,  -limit, limit))
    pitch_c = float(np.clip(pitch, -limit, limit))
    d_aligned = Rx(roll_c) @ (Ry(pitch_c) @ np.array([0.,0.,1.]))
    d_aligned /= (np.linalg.norm(d_aligned) + eps)
    return roll_c, pitch_c, d_aligned


def compute_gimbal_directions_imu(R_links, R_body, F_body_des, limit_deg=45):
    F_world = R_body @ F_body_des
    F_norm  = np.linalg.norm(F_world)
    if F_norm < 0.5:
        d_world = np.array([0., 0., 1.])
    else:
        d_world = F_world / F_norm
    gimbal_angles, d_body_list = [], []
    for i, R_i in enumerate(R_links):
        d_local = R_i.T @ d_world
        roll_i, pitch_i, d_local_achieved = compute_gimbal_angles_for_di(d_local, limit_deg)
        d_body_achieved = R_body.T @ (R_i @ d_local_achieved)
        gimbal_angles.append((roll_i, pitch_i))
        d_body_list.append(d_body_achieved)
    return gimbal_angles, d_body_list

# =============================================================================
#  FORWARD KINEMATICS  (2 links)
# =============================================================================
def forward_kinematics_imu(R_links, R_body, L):
    p_fk = np.zeros(3)
    rotor_w, joints_w = [], [p_fk.copy()]
    for R_i in R_links:
        lc = p_fk + R_i @ np.array([L/2, 0, 0])
        rotor_w.append(lc + R_i @ np.array([0,  half_gimbal_left, 0]))
        rotor_w.append(lc + R_i @ np.array([0, -half_gimbal_right, 0]))
        p_fk = p_fk + R_i @ np.array([L, 0, 0])
        joints_w.append(p_fk.copy())
    rotor_w  = np.array(rotor_w)
    joints_w = np.array(joints_w)
    r_com    = np.mean(rotor_w, axis=0)
    rotor_body  = (R_body.T @ (rotor_w  - r_com).T).T
    joints_body = (R_body.T @ (joints_w - r_com).T).T
    return rotor_body, joints_body


def forward_kinematics(q, L):
    """q: (1, 2) array — single joint between link 0 and link 1."""
    p_fk, R = np.zeros(3), np.eye(3)
    rotor_positions, p_joints = [], [p_fk.copy()]
    for i in range(2):
        lc = p_fk + R @ np.array([L/2, 0, 0])
        rotor_positions.append(lc + R @ np.array([0,  half_gimbal_left, 0]))
        rotor_positions.append(lc + R @ np.array([0, -half_gimbal_right, 0]))
        p_fk = p_fk + R @ np.array([L, 0, 0])
        p_joints.append(p_fk.copy())
        if i < 1:
            pitch, yaw = q[i]
            R = R @ Rz(yaw) @ Ry(pitch)
    rotor_positions = np.array(rotor_positions)
    r_com = np.mean(rotor_positions, axis=0)
    return rotor_positions - r_com, np.array(p_joints) - r_com


def compute_inertia(q_current):
    _, joints = forward_kinematics(q_current, L)
    I = np.zeros((3, 3))
    for pt in joints:
        r = pt
        I += link_mass * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
    I += np.eye(3) * 0.01
    # print(f"Inertia matrix I:\n{I}")
    return I

class CascadedAttitudeController:
    """
    Outer loop: attitude error (SO(3) formulation) → angle_rate_command
    Inner loop: angle_rate_error → torque_command
    """
    def __init__(self, dt_fast=0.02, dt_slow=0.04):
        self.dt_fast = dt_fast
        self.dt_slow = dt_slow
        self.outer_tick_count = 0
        
        # ──────── OUTER LOOP (Attitude P + I on SO(3) error) ────────────────
        # self.outer_kp = np.array([4800, 0, 0])    # [roll, pitch, yaw]
        # angle

        #For linear
        # self.outer_ki = np.array([10, 0, 0])   
        # self.outer_kp = np.array([0.0245, 0.0245, 0])    # [roll, pitch, yaw]
        # self.outer_ki = np.array([0.0, 0, 0])    
        
        self.outer_ki = np.array([10, 0, 0])   
        self.outer_kp = np.array([0.0245, 0.545, 0.01])    # [roll, pitch, yaw]
        self.outer_ki = np.array([0.0, 0, 0])        
        
        # Integration (attitude error vector accumulator)
        self.outer_integral = np.zeros(3)

        
        # ──────── INNER LOOP (Rate P + D) ────────────────────────────────────
        # omega
        # self.inner_kp = np.array([0.1, 0, 0.0])
        # self.inner_kd = np.array([0.008, 0.0, 0.0]) # 11.6

        #for linear
        # self.inner_kp = np.array([0.085, 0.8195, 0.0])
        # self.inner_kd = np.array([0.0075, 0.0075, 0.0])
        # self.inner_ki = np.array([1e-4, 0, 0])   

        self.inner_kp = np.array([0.085, 1.45, 0.102])
        self.inner_kd = np.array([0.0075, 0.0075, 0.001])
        self.inner_ki = np.array([1e-4, 0, 0])   

        self.inner_integral = np.zeros(3)
        
        
        # Derivative filtering
        self.rate_error_prev = np.zeros(3)
        self.rate_error_filtered = np.zeros(3)
        self.d_filter_alpha    = 1.0  

        # Output: angle rate command [rad/s]
        self.rate_cmd = np.zeros(3)

    def outer_loop(self, R_body_now, R_body_des):
        """
        Runs at dt_slow frequency (~25 Hz).
        Uses YOUR ORIGINAL SO(3) error formulation.
        Computes rate command from attitude error.
        """
        # YOUR ORIGINAL ERROR METRIC (keep this):
        e_R = -0.5 * vee(R_des.T @ R_body_now - R_body_now.T @ R_des)
        
        # Proportional term
        p_term = self.outer_kp * e_R
        
        # Integral term
        self.outer_integral += e_R * self.dt_slow
        self.outer_integral[:] = np.clip(self.outer_integral, -0.7, 0.7)
        i_term = self.outer_ki * self.outer_integral
        
        # Angle rate command [rad/s]
        self.rate_cmd = p_term + i_term
        
        # print(f"OMEGA: {self.rate_cmd}")
        #ONLY TO TUNE INNER LOOP:
        # self.rate_cmd = np.array([-0.01,0,0])

        # # Limit rate command
        # rate_limit = np.array([2.5, 2.5, 1.5])
        # self.rate_cmd[:] = np.clip(self.rate_cmd, -rate_limit, rate_limit)
        
        return self.rate_cmd.copy()
    
    def inner_loop(self, omega_body_now):
        """
        Runs at dt_fast frequency (~50 Hz).
        Computes torque from rate error.
        """
        # Rate error
        e_omega = self.rate_cmd - omega_body_now
        self.rate_error_filtered = (self.d_filter_alpha * e_omega + (1 - self.d_filter_alpha) * self.rate_error_filtered)

        # print(f"Omega_now: {omega_body_now}")
        # Proportional term
        p_term = self.inner_kp * e_omega
        
        # Derivative term
        d_term = self.inner_kd * ((self.rate_error_filtered - self.rate_error_prev) / self.dt_fast)
        self.rate_error_prev = self.rate_error_filtered.copy()
        
        #Integral term
        self.inner_integral += e_omega * self.dt_fast
        self.inner_integral[:] = np.clip(self.inner_integral, -0.5, 0.5)
        i_term = self.inner_ki * self.inner_integral


        # Torque command [Nm]
        # offset_torque = np.array([0.12, 0, 0])
        offset_torque = np.array([0.0, 0, 0.00])
        tau_cmd = p_term + d_term + offset_torque + i_term
        # print(tau_cmd)
        #tau_cmd[2]=0 
        # print(f"TAU: {tau_cmd}, p_term: {p_term}, d_term: {d_term}")
        # Limit torque
        # tau_limit = np.array([0.6, 0.6, 0.4])
        # tau_cmd[:] = np.clip(tau_cmd, -tau_limit, tau_limit)
        return tau_cmd
    
    def tick(self, R_body_now, R_body_des, omega_body_now, is_outer_tick=False):
        """
        Main call.
        is_outer_tick: True every ~2 inner loop ticks (runs outer at ~25 Hz)
        """
        if is_outer_tick:
            self.outer_loop(R_body_now, R_body_des)
        
        # Inner loop always runs
        tau_cmd = self.inner_loop(omega_body_now)
        
        return tau_cmd

# =============================================================================
#  ALLOCATOR  (6×4 W matrix, 4-element thrust vector)
# =============================================================================
class DracarysAllocator:
    def __init__(self):
        self.f     = cp.Variable(4)
        self.u_des = cp.Parameter(6)
        self.W     = cp.Parameter((6, 4))
        self._f_max = np.array(_MAX_THRUST_PER_MOTOR, dtype=float)

        self.W_f   = cp.Parameter((3, 4))    # force rows of W  (top 3 rows)
        self.W_tau = cp.Parameter((3, 4))    # torque rows of W (bottom 3 rows)
        self.F_des = cp.Parameter(3)         # desired force in body frame [N]
        self.tau_des = cp.Parameter(3) 

    def solve(self, W_val, u_des_val):
        self.W_f.value   = W_val[:3, :]
        self.W_tau.value = W_val[3:, :]
        self.W.value     = W_val
        self.F_des.value = u_des_val[:3]
        self.tau_des.value = u_des_val[3:]

        self.u_des.value = u_des_val
        # scale = [MAX_THRUST_N]*3 + [MAX_THRUST_N*L]*3
        # prob = cp.Problem(
        #     cp.Minimize(cp.sum_squares(self.W @ self.f - self.u_des/scale)),
        #     [self.f >= 0, self.f <= 1.0]
        # )
        # prob.solve(solver=cp.OSQP, warm_starting=True)
        # return self.f.value*MAX_THRUST_N if self.f.value is not None else np.zeros(4)
        prob = cp.Problem(
            cp.Minimize(cp.sum_squares(self.W_tau @ self.f - self.tau_des)),
            [
                self.W_f @ self.f == self.F_des,   # hard force constraint
                self.f >= 0,
                self.f <= MAX_THRUST_N
            ]
        )
        prob.solve(solver=cp.OSQP, warm_start=True)
 
        if self.f.value is not None:
            return self.f.value
 
        # ── Fallback: force tracking only, same bounds, no scaling ─────────
        scale = [MAX_THRUST_N]*3 + [MAX_THRUST_N*L]*3
        print("[ALLOC] Force equality infeasible — falling back to soft force")
        prob_soft = cp.Problem(
            cp.Minimize(cp.sum_squares(self.W @ self.f - self.u_des/scale)),
            [
                self.f >= 0,
                self.f <= 1
            ]
        )
        prob_soft.solve(solver=cp.OSQP, warm_start=True)
        return self.f.value*MAX_THRUST_N if self.f.value is not None else np.zeros(4)
 
# =============================================================================
#  JOINT ANGLE CONFIGS  (1 joint, shape (1, 2))
# =============================================================================
q_linear   = np.array([[0, 4*np.pi/9]])
q_quad  = np.zeros((1, 2))

# =============================================================================
#  SIMULATION / FLIGHT STATE
# =============================================================================
p      = np.array([0.0, 0.0, 0.0])
v      = np.zeros(3)
R_body = np.eye(3)
omega  = np.zeros(3)
R_des  = np.eye(3)

GIMBAL_ABORT_DEG = 40.0

Kp_z, Kd_z = 25.0, 0.0
z_prev   = [p[2]]
z_target = [0.08]
K_R_vec     = np.array([0, 0.0, 0.0])
k_omega_vec = np.array([0, 0.0, 0.0])

joystick   = {'left': np.zeros(2), 'active': False}
morph_state    = ['quad']
morph_progress = [0.0]
MORPH_DURATION = 10.0

allocator = DracarysAllocator()
cascaded_controller = CascadedAttitudeController(
    dt_fast=dt,      # 0.02 s (50 Hz)
    dt_slow=dt*4     # 0.04 s (25 Hz) — outer loop at half rate
)
outer_loop_counter = [0]


hist = {
    'p': [], 'joints': [], 'rotors': [],
    'omega': [], 'time': [], 'di': [], 'alpha': [],
    'gimbal_angles': [],
    'esc_vals': [],
}

sim_step   = [0]
total_time = 300.0
steps      = int(total_time / dt)

HARDWARE_MODE = False

# =============================================================================
#  NETWORK THREADS  (2 Picos)
# =============================================================================
def _recv_line(sock):
    buf = b""
    while b"\n" not in buf:
        chunk = sock.recv(1024)
        if not chunk:
            raise ConnectionError("socket closed")
        buf += chunk
    return buf.decode().strip()


def pico_thread(lid):
    TICK_S    = 0.02
    TIMEOUT_S = 5
    ip        = PICO_IPS[lid]
    tag       = f"[Pico {lid}]"

    sock = None
    pico_addr = (ip, TCP_PORT)

    while True:
        while not HARDWARE_MODE or disconnect_flag:
            time.sleep(0.2)

        print(f"{tag} Starting UDP to {ip}:{TCP_PORT}")

        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.settimeout(0.005)

            with tcp_lock:
                tcp_socks[lid] = sock

            print(f"{tag} UDP Ready")

        except Exception as e:
            print(f"{tag} UDP setup failed: {e}")
            time.sleep(2)
            continue

        try:
            while HARDWARE_MODE and not disconnect_flag:

                t0 = time.time()

                # ================================
                # Build Command
                # ================================
                with cmd_lock:
                    lim  = float(esc_limit[0])

                    esc1 = float(np.clip(
                        thrust_to_esc(motor_cmds[2*lid], 2*lid),
                        0., lim))

                    esc2 = float(np.clip(
                        thrust_to_esc(motor_cmds[2*lid+1], 2*lid+1),
                        0., lim))

                    gr = float(np.clip(gimbal_cmds[lid, 0], 0., 180.))
                    gp = float(np.clip(gimbal_cmds[lid, 1], 0., 180.))
                    jy = float(np.clip(joint_cmds[lid, 0], 0., 180.))
                    jp = float(np.clip(joint_cmds[lid, 1], 0., 180.))
                    
                    if(lid == 1):
                        gr = gr + 0.0
                    
                    if(lid == 0):
                        gr = gr + 20
                cmd_dict = {
                    "gimbal_roll":  gr,
                    "gimbal_pitch": gp,
                    "joint_yaw":    jy,
                    "joint_pitch":  90.0,
                    "esc1":         esc1*1,
                    "esc2":         esc2*1,
                }

                cmd = json.dumps(cmd_dict) + "\n"

                # ================================
                # Send UDP
                # ================================
                sock.sendto(cmd.encode(), pico_addr)
                t_send = time.time()

                log_pico_tx(lid, cmd_dict)

                # ================================
                # Receive UDP
                # ================================
                try:
                    raw, _ = sock.recvfrom(1024)
                    t_rx = time.time()

                    msg = json.loads(raw.decode().strip())

                except socket.timeout:
                    continue

                log_pico_rx(lid, msg)

                send_time = t_send - t0
                rx_time   = t_rx - t_send
                loop_time = t_rx - t0

                # print(
                #     f"[Pico {lid}] "
                #     f"Send: {send_time*1000:.2f} ms | "
                #     f"RX: {rx_time*1000:.2f} ms | "
                #     f"Total: {loop_time*1000:.2f} ms"
                # )

                # ================================
                # Parse Data
                # ================================
                q_arr  = np.array(msg["quat"], dtype=float)
                g_arr  = np.array(msg["gyro"], dtype=float) * (np.pi / 180.0)

                dist   = msg.get("distance")
                cal    = bool(msg.get("calibrated", False))

                dist_m = (float(dist) / 100.0) if dist is not None else -1.0

                # ================================
                # Update Shared State
                # ================================
                with imu_lock:

                    imu_quats[lid]      = q_arr
                    imu_fresh[lid]      = True
                    imu_calibrated[lid] = cal


                    if lid == ULTRASONIC_LINK and dist_m > 0.0:
                        z_ultrasonic[0]  = dist_m
                        z_ultra_fresh[0] = True

                    if lid == BODY_IMU_LINK:
                        hw_R_body[0] = imu_corrected_R(
                            q_arr, BODY_IMU_LINK
                        )
                        hw_omega[0]  = g_arr

                # ================================
                # Loop Timing
                # ================================
                elapsed = time.time() - t0

                if elapsed < TICK_S:
                    time.sleep(TICK_S - elapsed)

        except Exception as e:

            print(f"{tag} UDP Error: {e}")

            with tcp_lock:
                tcp_socks.pop(lid, None)

            try:
                sock.close()
            except Exception:
                pass

            time.sleep(2)
# =============================================================================
#  GET LINK ROTATION MATRICES  (2 links)
# =============================================================================
def get_link_rotations(q_current):
    if HARDWARE_MODE:
        with imu_lock:
            quats = [imu_quats[i].copy() for i in range(2)]
        R_links = [imu_corrected_R(quats[i], i) for i in range(2)]
        return R_links
    else:
        R = R_body.copy()
        R_links = []
        for i in range(2):
            R_links.append(R.copy())
            if i < 1:
                pitch, yaw = q_current[i]
                R = R @ Rz(yaw) @ Ry(pitch)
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
#  MORPHING
# =============================================================================
def get_current_q():
    state = morph_state[0]
    prog  = morph_progress[0]
    if state == 'quad':      return q_quad.copy()
    if state == 'linear':    return q_linear.copy()
    if state == 'to_linear': return (1-prog)*q_quad   + prog*q_linear
    return                          (1-prog)*q_linear + prog*q_quad

def update_morph():
    state = morph_state[0]
    if state in ('to_linear', 'to_quad'):
        morph_progress[0] = min(1.0, morph_progress[0] + dt/MORPH_DURATION)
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

    lx_raw, ly_raw = joystick['left']
    def _joy_scale(v, dead=0.12):
        mag = abs(v)
        if mag < dead: return 0.0
        return np.sign(v) * ((mag-dead)/(1.0-dead))**2
    lx = _joy_scale(lx_raw)
    ly = _joy_scale(ly_raw)

    yaw_now   = np.arctan2(R_body[1,0], R_body[0,0])
    F_lateral = Rz(yaw_now) @ np.array([lx*MAX_FXY, ly*MAX_FXY, 0.])

    if HARDWARE_MODE:
        with imu_lock:
            z_raw = z_ultrasonic[0]
            z_ultra_fresh[0] = False
            print(f"Raw ultrasonic z: {z_raw:.4f} m, previous: {z_prev[0]:.4f} m")
        # z_filt = (0.15*z_raw + 0.85*z_prev[0]) if z_raw > 0.0 else z_prev[0]
        ULTRA_SPIKE_THRESHOLD = 0.01   # metres — tune this
        if z_raw > 0.0:
            if z_prev[0] > 0.0 and abs(z_raw - z_prev[0]) > ULTRA_SPIKE_THRESHOLD:
                z_filt = z_prev[0]    # spike detected — hold last good reading
            else:
                z_filt = 0.8 * z_raw + 0.2 * z_prev[0]
        else:
            z_filt = z_prev[0]

    else:
        z_filt = p[2]
    z_err = z_target[0] - z_filt
    if sim_step[0] <= 1:
        z_derr = 0.0
    else:
        z_derr = (z_filt - z_prev[0]) / dt

    z_prev[0] = z_filt
    Fz = np.clip(M_total*g + Kp_z*z_err - Kd_z*z_derr, 0., 80.)
    print(f"Mg: {M_total*g}, kp: {Kp_z*z_err}")
    F_world_des = F_lateral + np.array([0., 0., Fz])
    F_body_des  = R_body.T @ F_world_des

    R_links = get_link_rotations(q)
    r_prime, p_joints_body = forward_kinematics_imu(R_links, R_body, L)

    gimbal_angles, d_body_list = compute_gimbal_directions_imu(
        R_links, R_body, F_body_des, limit_deg=45)

    # ── AUTO-ABORT ────────────────────────────────────────────────────────────
    for k, (r_rad, p_rad) in enumerate(gimbal_angles):
        if abs(np.rad2deg(r_rad)) > GIMBAL_ABORT_DEG or abs(np.rad2deg(p_rad)) > GIMBAL_ABORT_DEG:
            if not abort_active[0]:
                abort_active[0] = True
                with cmd_lock:
                    motor_cmds[:] = 0.0
                    gimbal_cmds[:] = 90.0
                    reset_gimbal_actual()
                print(
                    f"[AUTO-ABORT] Gimbal L{k+1} exceeded {GIMBAL_ABORT_DEG}°: "
                    f"roll={np.rad2deg(r_rad):+.2f}°  pitch={np.rad2deg(p_rad):+.2f}°"
                )
            break

    # ── Build W (6×4) from link IMU directions ────────────────────────────────
    W_val = np.zeros((6, 4))
    K_TAU = 0.02
    SPIN_DIR = [1, -1, -1, 1]
    for j in range(2):
        d = d_body_list[j]
        if np.linalg.norm(d) < 0.1:
            continue
        W_val[:3, 2*j]   = d
        W_val[:3, 2*j+1] = d
        W_val[3:, 2*j]   = np.cross(r_prime[2*j],   d)
        # print(f"Rotor {2*j} position in body frame: {r_prime[2*j]}, direction: {d}")
        # print(f"Rotor {2*j+1} position in body frame: {r_prime[2*j+1]}, direction: {d}")
        W_val[3:, 2*j+1] = np.cross(r_prime[2*j+1], d)
        W_val[3:, 2*j] += SPIN_DIR[2*j] * K_TAU * d
        W_val[3:, 2*j+1] += SPIN_DIR[2*j+1] * K_TAU * d


    # R_des[:] = Rz(yaw_now)
    # R_des[:] = Rx(np.deg2rad(0.0))
    yaw_desired = np.deg2rad(162.0) 
    R_des[:] = Rz(yaw_desired)
    is_outer_tick = (outer_loop_counter[0] % 2 == 0)
    outer_loop_counter[0] += 1

    # Get cascaded controller output (using SO(3) formulation)
    tau_d = cascaded_controller.tick(
        R_body_now=R_body,
        R_body_des=R_des,
        omega_body_now=omega,
        is_outer_tick=is_outer_tick
    )
    # print(tau_d)
    u_des = np.concatenate([F_body_des, tau_d])
    f_cmd = allocator.solve(W_val, u_des)   # length-4 vector [N]

    if HARDWARE_MODE:
        g_servo = np.array([
            [np.clip(90.0 + np.rad2deg(r),  0., 180.),
             np.clip(90.0 - np.rad2deg(pi), 0., 180.)]
            for r, pi in gimbal_angles
        ])

        j_servo = np.zeros((2, 2))
        j_servo[0, 0] = 180.0
        j_servo[0, 1] = 90.0
        j_servo[1, 0] = np.clip(90.0 - np.rad2deg(q[0, 1]), 0., 180.)
        j_servo[1, 1] = np.clip( 90.0 + np.rad2deg(q[0, 0]), 0., 180.)

        with cmd_lock:
            if abort_active[0]:
                motor_cmds[:]  = 0.0
                gimbal_cmds[:] = 90.0
            else:
                motor_cmds[:]  = f_cmd
                gimbal_cmds[:] = g_servo
                joint_cmds[:]  = j_servo

    I_body_current = compute_inertia(q)

    if HARDWARE_MODE:
        with imu_lock:
            R_body[:] = hw_R_body[0].copy()
            omega[:]  = hw_omega[0].copy()
            z_real    = z_ultrasonic[0]
        if z_real > 0.0:
            p[2] = z_prev[0]
        lim      = float(esc_limit[0])
        f_actual = np.array([
            np.clip(f_cmd[i], 0.0, lim * _MAX_THRUST_PER_MOTOR[i]) for i in range(4)
        ])
        ach_wrench = W_val @ f_actual
        F_world    = R_body @ ach_wrench[:3] + np.array([0, 0, -M_total*g])
        v.__iadd__((F_world / M_total) * dt)
        v[:] *= 0.98
        p[0] += v[0] * dt
        p[1] += v[1] * dt
        p[2]  = max(0., p[2])
        alpha_body = np.linalg.inv(I_body_current) @ ach_wrench[3:]
    else:
        lim      = float(esc_limit[0])
        f_actual = np.array([
            np.clip(
                f_cmd[i] + np.random.normal(0, thrust_noise_std / max(_MAX_THRUST_PER_MOTOR[i], 1e-6)),
                0.0,
                lim * _MAX_THRUST_PER_MOTOR[i]
            ) for i in range(4)
        ])
        ach_wrench = W_val @ f_actual
        alpha_body = np.linalg.inv(I_body_current) @ ach_wrench[3:]
        F_world    = R_body @ ach_wrench[:3] + np.array([0, 0, -M_total*g])
        v.__iadd__((F_world / M_total) * dt)
        v[:] *= 0.98
        p.__iadd__(v * dt)
        p[2] = max(0., p[2])
        omega.__iadd__(alpha_body * dt)
        skew = np.array([[0,-omega[2],omega[1]],[omega[2],0,-omega[0]],[-omega[1],omega[0],0]])
        R_body[:] = R_body @ (np.eye(3) + dt*skew)
        U, _, Vt = np.linalg.svd(R_body)
        R_body[:] = U @ Vt

    lim = float(esc_limit[0])
    if HARDWARE_MODE:
        esc_sent_log = [
            (thrust_to_esc(motor_cmds[2*k],   2*k),
             thrust_to_esc(motor_cmds[2*k+1], 2*k+1))
            for k in range(2)
        ]
    else:
        esc_sent_log = [(0.0, 0.0)] * 2

    mode_str = "HW" if HARDWARE_MODE else "SIM"
    log_tick(
        t             = t,
        z_desired     = z_target[0],
        f_desired     = f_cmd   if f_cmd   is not None else np.zeros(4),
        f_actual      = f_actual,
        u_des         = u_des,
        ach_wrench    = ach_wrench,
        W_val         = W_val,
        gimbal_angles = gimbal_angles,
        v_z           = float(v[2]),
        esc_lim       = lim,
        esc_sent      = esc_sent_log,
        mode          = mode_str,
    )

    d_i_mean = np.mean(np.array(d_body_list), axis=0)
    hist['p'].append(p.copy())
    hist['joints'].append(p + (R_body @ p_joints_body.T).T)
    hist['omega'].append(omega.copy())
    hist['time'].append(t)
    hist['di'].append(d_i_mean.copy())
    hist['alpha'].append(alpha_body.copy())
    hist['rotors'].append(p + (R_body @ r_prime.T).T)
    hist['gimbal_angles'].append([(np.rad2deg(r), np.rad2deg(pi)) for r,pi in gimbal_angles])
    hist['esc_vals'].append([
        (thrust_to_esc(motor_cmds[2*k],   2*k),
         thrust_to_esc(motor_cmds[2*k+1], 2*k+1))
        for k in range(2)
    ])


sim_tick()

# =============================================================================
#  FIGURE
# =============================================================================
BG, FG, ACC = '#0a0a0f', '#e0d5c5', '#ff6b35'
GREEN, BLUE, GOLD = '#a8e6a3', '#44aaff', '#f0c040'
RED = '#ff3333'

fig = plt.figure(figsize=(26, 12), facecolor=BG)
fig.suptitle('DRACARYS  —  2-LINK',
             color=FG, fontsize=15, fontweight='bold', y=0.98)

gs = gridspec.GridSpec(4, 6, figure=fig,
                       left=0.03, right=0.98,
                       top=0.93, bottom=0.10,
                       wspace=0.38, hspace=0.55)

ax3d  = fig.add_subplot(gs[:, :2], projection='3d')
ax_om = fig.add_subplot(gs[0, 2])
ax_di = fig.add_subplot(gs[1, 2])
ax_al = fig.add_subplot(gs[2, 2])
ax_gt = fig.add_subplot(gs[:2, 3])
ax_joy= fig.add_subplot(gs[2:, 4:])
ax_esc = fig.add_subplot(gs[2:, 3])

ax_btn_q2l      = fig.add_axes([0.85, 0.84, 0.09, 0.055])
ax_btn_l2q      = fig.add_axes([0.85, 0.77, 0.09, 0.055])
ax_status_morph = fig.add_axes([0.85, 0.70, 0.09, 0.055])
ax_btn_hw       = fig.add_axes([0.535, 0.32, 0.09, 0.055])
ax_btn_abort    = fig.add_axes([0.535, 0.42, 0.09, 0.055])
ax_btn_disc     = fig.add_axes([0.535, 0.50, 0.09, 0.055])

# ── 3D ───────────────────────────────────────────────────────────────────────
ax3d.set_facecolor(BG)
ax3d.tick_params(colors=FG, labelsize=7)
for attr in ['set_xlabel','set_ylabel','set_zlabel']:
    getattr(ax3d, attr)(attr[-7], color=FG)
ax3d.set_xlim(-AXIS_LIM, AXIS_LIM)
ax3d.set_ylim(-AXIS_LIM, AXIS_LIM)
ax3d.set_zlim(0, 0.8)
ax3d.set_title('3D View', color=FG, fontsize=9)

base_link_line, = ax3d.plot([], [], [], '-o', lw=4, color=ACC)   # Base link (different color)
link_line,   = ax3d.plot([], [], [], '-o', lw=4,  color=FG)
com_traj,    = ax3d.plot([], [], [], '--', lw=1,  color=ACC, alpha=0.4)
gimbal_lines = [ax3d.plot([], [], [], lw=3,   color=ACC)[0]  for _ in range(2)]
motor_discs  = [ax3d.plot([], [], [], lw=1.5, color=BLUE)[0] for _ in range(4)]
motor_pts    = ax3d.scatter([], [], [], s=60, c=BLUE, zorder=5)
status_text  = ax3d.text2D(0.02, 0.97, '', transform=ax3d.transAxes,
                            color=ACC, fontsize=8, va='top')

# ── Telemetry ─────────────────────────────────────────────────────────────────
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

l_om = setup_telem(ax_om, 'Angular Velocity (rad/s)',    (-0.6, 0.6),
                   ['Wx','Wy','Wz'], [ACC, BLUE, GREEN])
l_di = setup_telem(ax_di, 'Thrust Direction d_i (mean)', (-0.2, 1.1),
                   ['dx','dy','dz'], [ACC, BLUE, GREEN])
l_al = setup_telem(ax_al, 'Angular Accel (rad/s²)',      (-2.5, 2.5),
                   ['ax','ay','az'], [ACC, BLUE, GREEN])

# ── Gimbal table (2 rows) ─────────────────────────────────────────────────────
GIMBAL_COLORS = [ACC, BLUE]
ax_gt.set_facecolor('#0d0d14'); ax_gt.set_xlim(0,1); ax_gt.set_ylim(0,1); ax_gt.axis('off')
ax_gt.set_title('Gimbal Angles  (Roll / Pitch)  [°]', color=FG, fontsize=9, pad=6)
ax_gt.text(0.05, 0.93, 'Link',  color='#888', fontsize=8, fontweight='bold', transform=ax_gt.transAxes)
ax_gt.text(0.40, 0.93, 'Roll',  color='#888', fontsize=8, fontweight='bold', transform=ax_gt.transAxes)
ax_gt.text(0.67, 0.93, 'Pitch', color='#888', fontsize=8, fontweight='bold', transform=ax_gt.transAxes)
ax_gt.axhline(0.90, color='#333', lw=0.8, xmin=0.02, xmax=0.98)

ROW_Y = [0.65, 0.30]
gimbal_roll_texts, gimbal_pitch_texts = [], []
for k in range(2):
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
    gimbal_roll_texts.append(rt); gimbal_pitch_texts.append(pt)

# ── ESC table (2 rows) ────────────────────────────────────────────────────────
ax_esc.set_facecolor('#0d0d14')
ax_esc.set_xlim(0, 1); ax_esc.set_ylim(0, 1)
ax_esc.axis('off')
ax_esc.set_title('ESC Throttle  (ESC1 / ESC2)  [0–1]', color=FG, fontsize=9, pad=6)

ax_esc.text(0.05, 0.93, 'Link', color='#888', fontsize=8, fontweight='bold',
            transform=ax_esc.transAxes)
ax_esc.text(0.38, 0.93, 'ESC 1', color='#888', fontsize=8, fontweight='bold',
            transform=ax_esc.transAxes)
ax_esc.text(0.65, 0.93, 'ESC 2', color='#888', fontsize=8, fontweight='bold',
            transform=ax_esc.transAxes)
ax_esc.axhline(0.90, color='#333', lw=0.8, xmin=0.02, xmax=0.98)

ESC_ROW_Y = [0.45, 0.30]
esc1_texts, esc2_texts = [], []
esc1_bars, esc2_bars = [], []

BAR_BG_X = 0.36
BAR_W    = 0.28
BAR_H    = 0.10

for k in range(2):
    y = ESC_ROW_Y[k]; c = GIMBAL_COLORS[k]
    ax_esc.text(0.05, y, f'  L{k+1}', color=c, fontsize=10, fontweight='bold',
                transform=ax_esc.transAxes, va='center')
    for xb in [BAR_BG_X, BAR_BG_X + 0.27]:
        ax_esc.add_patch(plt.Rectangle(
            (xb, y - BAR_H/2), BAR_W, BAR_H,
            transform=ax_esc.transAxes,
            color='#1a1a28', zorder=0, clip_on=False
        ))
    b1 = plt.Rectangle(
        (BAR_BG_X, y - BAR_H/2), 0.0, BAR_H,
        transform=ax_esc.transAxes, color=GREEN, zorder=2, clip_on=False
    )
    ax_esc.add_patch(b1); esc1_bars.append(b1)
    b2 = plt.Rectangle(
        (BAR_BG_X + 0.27, y - BAR_H/2), 0.0, BAR_H,
        transform=ax_esc.transAxes, color=BLUE, zorder=2, clip_on=False
    )
    ax_esc.add_patch(b2); esc2_bars.append(b2)

    t1 = ax_esc.text(BAR_BG_X + 0.01, y, '0.000', color=FG, fontsize=9,
                     fontfamily='monospace', fontweight='bold',
                     transform=ax_esc.transAxes, va='center')
    t2 = ax_esc.text(BAR_BG_X + 0.28, y, '0.000', color=FG, fontsize=9,
                     fontfamily='monospace', fontweight='bold',
                     transform=ax_esc.transAxes, va='center')
    esc1_texts.append(t1); esc2_texts.append(t2)


def _esc_bar_color(val, lim):
    if lim < 1e-6: return GREEN
    frac = val / lim
    if frac < 0.6:  return GREEN
    if frac < 0.85: return GOLD
    return ACC


# ── Morph / control buttons ───────────────────────────────────────────────────
btn_q2l = Button(ax_btn_q2l, 'Bend → Linear', color='#1a1a2e', hovercolor='#2a2a4e')
btn_l2q = Button(ax_btn_l2q, 'Linear → Bend', color='#1a2e1a', hovercolor='#2a4e2a')
btn_hw  = Button(ax_btn_hw,  'SIM MODE',       color='#2e1a1a', hovercolor='#4e2a2a')

for btn in [btn_q2l, btn_l2q, btn_hw]:
    btn.label.set_color(FG); btn.label.set_fontsize(8)

ax_status_morph.set_facecolor('#0d0d14'); ax_status_morph.axis('off')
morph_status_txt = ax_status_morph.text(
    0.5, 0.5, 'Shape: BENT', color=GREEN,
    fontsize=9, fontweight='bold', ha='center', va='center',
    transform=ax_status_morph.transAxes)

btn_abort = Button(ax_btn_abort, 'ABORT',      color='#3a0000', hovercolor='#6a0000')
btn_disc  = Button(ax_btn_disc,  'DISCONNECT', color='#1a1a00', hovercolor='#3a3a00')
btn_abort.label.set_color('#ff4444'); btn_abort.label.set_fontsize(9); btn_abort.label.set_fontweight('bold')
btn_disc.label.set_color('#ffdd44');  btn_disc.label.set_fontsize(9);  btn_disc.label.set_fontweight('bold')


def on_abort(event):
        abort_active[0] = True
        with cmd_lock:
            motor_cmds[:] = 0.0
            gimbal_cmds[:] = 90.0
        reset_gimbal_actual()
        btn_abort.label.set_text('ABORTED — click to reset')
        ax_btn_abort.set_facecolor('#5a0000')
        print("[ABORT] ESCs zeroed. Gimbals set to 90°.")


def on_disconnect(event):
    global disconnect_flag
    print("[DISCONNECT] Closing all Pico connections...")

    disconnect_flag = True

    # 🔴 FORCE STOP EVERYTHING
    with cmd_lock:
        motor_cmds[:] = 0.0
        gimbal_cmds[:] = 90.0

    abort_active[0] = True   # ensure system stays in abort
    reset_gimbal_actual()

    with tcp_lock:
        connections = dict(tcp_socks)
    for pico_id, sock in connections.items():
        try:
            sock.close()
            print(f"  [Pico {pico_id}] Closed.")
        except Exception as e:
            print(f"  [Pico {pico_id}] Close error: {e}")
    with tcp_lock:
        tcp_socks.clear()
    print("Done.")
    btn_disc.label.set_text('DISCONNECTED')
    ax_btn_disc.set_facecolor('#3a3a00')
    btn_hw.label.set_text('LOCKED')
    ax_btn_hw.set_facecolor('#1a1a1a')


btn_abort.on_clicked(on_abort)
btn_disc.on_clicked(on_disconnect)

def on_quad_to_linear(event):
    if morph_state[0] == 'quad':
        morph_state[0] = 'to_linear'; morph_progress[0] = 0.0

def on_linear_to_quad(event):
    if morph_state[0] == 'linear':
        morph_state[0] = 'to_quad'; morph_progress[0] = 0.0

_pico_threads_started = [False]

def on_hw_toggle(event):
    global HARDWARE_MODE, disconnect_flag
    HARDWARE_MODE = not HARDWARE_MODE

    if disconnect_flag:
        print("[HW] Cannot re-enable — session disconnected. Restart to reconnect.")
        return

    if HARDWARE_MODE:
        reset_gimbal_actual()
        z_prev[0] = 0.0
        btn_hw.label.set_text('HW MODE')
        ax_btn_hw.set_facecolor('#1a2e1a')
        if not _pico_threads_started[0]:
            for lid in PICO_IPS:
                threading.Thread(target=pico_thread, args=(lid,),
                                 daemon=True, name=f"pico-{lid}").start()
            _pico_threads_started[0] = True
            print(f"[HW] Started {len(PICO_IPS)} Pico TCP threads")
        else:
            print("[HW] Hardware mode re-enabled — threads reconnecting")
    else:
        z_prev[0] = 0.0
        btn_hw.label.set_text('SIM MODE')
        ax_btn_hw.set_facecolor('#2e1a1a')
        print("[HW] Hardware mode disabled")

btn_q2l.on_clicked(on_quad_to_linear)
btn_l2q.on_clicked(on_linear_to_quad)
btn_hw.on_clicked(on_hw_toggle)

# ── Joystick ──────────────────────────────────────────────────────────────────
ax_joy.set_facecolor('#0d0d14')
ax_joy.set_xlim(-1.15, 1.15); ax_joy.set_ylim(-1.15, 1.15); ax_joy.set_aspect('equal')
ax_joy.set_title('LEFT  ·  Fx / Fy  (lateral)', color=FG, fontsize=8)
ax_joy.tick_params(left=False, bottom=False, labelleft=False, labelbottom=False)
for sp in ax_joy.spines.values(): sp.set_color('#1e1e2e')
for r in [0.5, 1.0]:
    ax_joy.add_patch(plt.Circle((0,0), r, fill=False, color='#1e2e3a', lw=1))
ax_joy.axhline(0, color='#1e2e3a', lw=0.7); ax_joy.axvline(0, color='#1e2e3a', lw=0.7)
ax_joy.add_patch(plt.Circle((0,0), 1., fill=False, color='#334', lw=2))
ax_joy.text( 0.02,  1.08, '+Fx (fwd)',  color='#888', fontsize=6, ha='center')
ax_joy.text( 0.02, -1.12, '-Fx (back)', color='#888', fontsize=6, ha='center')
ax_joy.text( 1.05,  0,    '+Fy',        color='#888', fontsize=6, ha='left')
ax_joy.text(-1.12,  0,    '-Fy',        color='#888', fontsize=6, ha='right')
nub, = ax_joy.plot([0], [0], 'o', ms=22, color=ACC, alpha=0.9, zorder=5)

# ── Altitude slider ───────────────────────────────────────────────────────────
ax_slider = fig.add_axes([0.25, 0.1, 0.50, 0.022])
ax_slider.set_facecolor('#12121a')
slider = Slider(ax_slider, 'z target (m)', 0.0, 0.5,
                valinit=0.0, color=GREEN, track_color='#1e1e2e')
slider.label.set_color(FG); slider.valtext.set_color(FG)
fig.text(0.255, 0.09, '0 cm',  color='#667', fontsize=7, ha='left')
fig.text(0.745, 0.09, '50 cm', color='#667', fontsize=7, ha='right')
fig.text(0.500, 0.091, 'Altitude setpoint  —  PID holds drone at this height',
         color='#888', fontsize=7, ha='center')

def on_slider(val):
    z_target[0] = val
slider.on_changed(on_slider)

# ── ESC throttle limit slider ─────────────────────────────────────────────────
ax_esc_slider = fig.add_axes([0.25, 0.17, 0.50, 0.022])
ax_esc_slider.set_facecolor('#12121a')
esc_slider = Slider(ax_esc_slider, 'ESC limit', 0.0, 1.0,
                    valinit=0.1, color=ACC, track_color='#1e1e2e')
esc_slider.label.set_color(FG); esc_slider.valtext.set_color(FG)
fig.text(0.255, 0.16, '0%',   color='#667', fontsize=7, ha='left')
fig.text(0.745, 0.16, '100%', color='#667', fontsize=7, ha='right')
fig.text(0.500, 0.16, 'ESC throttle limit  —  hard ceiling applied to all motor commands',
         color='#888', fontsize=7, ha='center')

def on_esc_slider(val):
    esc_limit[0] = float(val)
esc_slider.on_changed(on_esc_slider)

# ── Input handlers ────────────────────────────────────────────────────────────
def _joy_xy(event):
    if event.inaxes == ax_joy and event.xdata is not None:
        x = np.clip(event.xdata, -1, 1); y = np.clip(event.ydata, -1, 1)
        r = np.hypot(x, y)
        if r > 1.: x, y = x/r, y/r
        return x, y
    return None, None

def on_press(event):
    x, y = _joy_xy(event)
    if x is not None:
        joystick['active'] = True; joystick['left'][:] = [x, y]

def on_motion(event):
    if joystick['active']:
        x, y = _joy_xy(event)
        if x is not None: joystick['left'][:] = [x, y]

def on_release(event):
    joystick['active'] = False; joystick['left'][:] = [0, 0]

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
    if frac < 0.6:    return GREEN
    elif frac < 0.85: return GOLD
    else:             return ACC

MORPH_STATE_COLORS = {'quad': GREEN, 'to_linear': GOLD, 'linear': BLUE, 'to_quad': GOLD}
MORPH_STATE_LABELS = {
    'quad':      'Shape: BENT  ⌐',
    'to_linear': 'Morphing → Linear',
    'linear':    'Shape: LINEAR ─',
    'to_quad':   'Morphing → Bent',
}

def update(frame):
    for _ in range(SKIP):
        if sim_step[0] >= steps: return
        if not joystick['active']:
            joystick['left'][0] = float(kb['d'] - kb['a'])
            joystick['left'][1] = float(kb['w'] - kb['s'])
        sim_tick()

    lx, ly = joystick['left']
    nub.set_data([lx], [ly])

    idx    = len(hist['p']) - 1
    joints = hist['joints'][idx]
    rotors = hist['rotors'][idx]

    # link_line.set_data(joints[:,0], joints[:,1])
    # link_line.set_3d_properties(joints[:,2])
    # Base link
    base_link_line.set_data(joints[:2,0], joints[:2,1])
    base_link_line.set_3d_properties(joints[:2,2])

    # Second link
    link_line.set_data(joints[1:,0], joints[1:,1])
    link_line.set_3d_properties(joints[1:,2])
    motor_pts._offsets3d = (rotors[:,0], rotors[:,1], rotors[:,2])

    traj = np.array(hist['p'])
    tail = traj[max(0, len(traj)-400):]
    com_traj.set_data(tail[:,0], tail[:,1]); com_traj.set_3d_properties(tail[:,2])

    for j in range(2):
        m1, m2 = rotors[2*j], rotors[2*j+1]
        gimbal_lines[j].set_data([m1[0],m2[0]], [m1[1],m2[1]])
        gimbal_lines[j].set_3d_properties([m1[2],m2[2]])

    theta = np.linspace(0, 2*np.pi, 20); dr = 0.05
    for j in range(4):
        cx,cy,cz = rotors[j]
        motor_discs[j].set_data(cx+dr*np.cos(theta), cy+dr*np.sin(theta))
        motor_discs[j].set_3d_properties(np.full_like(theta, cz))

    t_arr = np.array(hist['time']); t_now = t_arr[-1]
    mask  = t_arr >= max(0, t_now-30); t_w = t_arr[mask]
    for ax in [ax_om, ax_di, ax_al]:
        ax.set_xlim(max(0, t_now-30), max(30, t_now))
    for k, arr in enumerate([np.array(hist['omega'])[mask],
                              np.array(hist['di'])[mask],
                              np.array(hist['alpha'])[mask]]):
        for c, col in enumerate(arr.T):
            [l_om, l_di, l_al][k][c].set_data(t_w, col)

    # ── gimbal table ──────────────────────────────────────────────────────────
    g_angles = hist['gimbal_angles'][idx]
    for k in range(2):
        rd, pd = g_angles[k]
        gimbal_roll_texts[k].set_text(f'{rd:+7.2f}°'); gimbal_roll_texts[k].set_color(_angle_color(rd))
        gimbal_pitch_texts[k].set_text(f'{pd:+7.2f}°'); gimbal_pitch_texts[k].set_color(_angle_color(pd))

    # ── ESC table ─────────────────────────────────────────────────────────────
    esc_vals = hist['esc_vals'][idx]
    lim = float(esc_limit[0])
    for k in range(2):
        e1, e2 = esc_vals[k]
        esc1_texts[k].set_text(f'{e1:.3f}')
        esc2_texts[k].set_text(f'{e2:.3f}')
        bar_w1 = min(BAR_W * (e1 / lim if lim > 1e-6 else 0.0), BAR_W)
        bar_w2 = min(BAR_W * (e2 / lim if lim > 1e-6 else 0.0), BAR_W)
        esc1_bars[k].set_width(bar_w1)
        esc2_bars[k].set_width(bar_w2)
        esc1_bars[k].set_facecolor(_esc_bar_color(e1, lim))
        esc2_bars[k].set_facecolor(_esc_bar_color(e2, lim))

    state = morph_state[0]
    morph_status_txt.set_text(MORPH_STATE_LABELS[state])
    morph_status_txt.set_color(MORPH_STATE_COLORS[state])

    btn_q2l.set_active(state == 'quad');   btn_l2q.set_active(state == 'linear')
    ax_btn_q2l.set_facecolor('#1a1a2e' if state=='quad'   else '#111118')
    ax_btn_l2q.set_facecolor('#1a2e1a' if state=='linear' else '#111118')

    hw_str  = 'HW MODE' if HARDWARE_MODE else 'SIM MODE'
    imu_ok  = sum(imu_fresh)      if HARDWARE_MODE else 2
    cal_ok  = sum(imu_calibrated) if HARDWARE_MODE else 2
    with tcp_lock:
        tcp_ok = sum(1 for s in tcp_socks.values() if s is not None) if HARDWARE_MODE else 2
    if HARDWARE_MODE:
        with imu_lock: z_disp = z_ultrasonic[0]
        z_src = f'z_ultra={z_disp:.3f}m' if z_disp > 0 else 'z_ultra=---'
    else:
        z_src = f'z_sim={p[2]:.3f}m'

    imu_summary = '  '.join(
        f'L{i+1}:y={IMU_YAW_DEG[i]:+d}°'
        f'[{"".join(("+" if s>0 else "-")+"XYZ"[a] for a,s in enumerate(IMU_AXIS_SIGN[i]))}]'
        for i in range(2)
    )

    abort_str = '  ABORTED' if abort_active[0] else ''
    yaw_now_deg = get_yaw_deg(R_body)
    yaw_des_deg = np.rad2deg(np.arctan2(R_des[1, 0], R_des[0, 0]))
    status_text.set_text(
        f'p=({p[0]:.2f},{p[1]:.2f},{p[2]:.2f})  {z_src}\n'
        f'z_tgt={z_target[0]:.2f}m  z_err={z_target[0]-z_prev[0]:+.3f}m\n'
        f'Fx={lx*MAX_FXY:+.1f}N  Fy={ly*MAX_FXY:+.1f}N\n'
        f'yaw={yaw_now_deg:+.1f}°  yaw_des={yaw_des_deg:+.1f}°  yaw_err={yaw_des_deg-yaw_now_deg:+.1f}°\n'
        f'|ω|={np.linalg.norm(omega):.3f} rad/s  {hw_str}{abort_str}\n'
        f'IMU:{imu_ok}/2  CAL:{cal_ok}/2  UDP:{tcp_ok}/2'
        f'  ESC_lim={esc_limit[0]:.2f}\n'
        f'R_body=L{BODY_IMU_LINK+1}  {imu_summary}'
    )
    status_text.set_color('#ff4444' if abort_active[0] else ACC)

    return (link_line, com_traj, motor_pts,
            *gimbal_lines, *motor_discs, nub,
            *l_om, *l_di, *l_al,
            *gimbal_roll_texts, *gimbal_pitch_texts,
            *esc1_texts, *esc2_texts,
            *esc1_bars,  *esc2_bars,
            status_text, morph_status_txt)


ani = FuncAnimation(fig, update,
                    frames=range(0, steps//SKIP),
                    interval=30, blit=False)

plt.show()