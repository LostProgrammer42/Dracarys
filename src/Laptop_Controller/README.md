# Laptop Controller — `controller_code.py`

## Overview

This script runs on a **laptop or PC** and acts as the master brain of the DRACARYS 2-link morphing drone. It does four things simultaneously:

1. **Solves a physics problem every tick** — given the current orientation of the drone and a desired force/torque, it computes exactly how hard each of the 4 motors must spin and where each gimbal must point.
2. **Runs a control loop** — a cascaded PID controller that keeps the drone level and at the correct altitude.
3. **Communicates with the hardware** — sends computed commands to both ESP32 boards over WiFi and reads back IMU quaternions, gyro, and ultrasonic distance.
4. **Renders a live dashboard** — a Matplotlib window showing the 3D drone state, telemetry plots, gimbal angles, ESC throttle bars, and interactive controls.

---

## Dependencies

```bash
pip install numpy scipy cvxpy matplotlib
```

| Package | Purpose |
|---------|---------|
| `numpy` | All vector/matrix maths — rotations, forces, PID arithmetic |
| `scipy` | `Rotation` class for quaternion ↔ rotation matrix conversion |
| `cvxpy` | Convex optimiser for the wrench allocator (OSQP solver, installed automatically) |
| `matplotlib` | Live dashboard — 3D view, plots, sliders, buttons |

---

## How to Connect and Run

### Step 1 — Connect all devices to the same WiFi hotspot

All three devices (laptop + 2× ESP32) **must be on the same WiFi network**. The easiest way is to use a mobile hotspot:

- Turn on hotspot on your phone (or use a router)
- Connect the laptop to that hotspot
- Power on each ESP32 board — they auto-connect to the WiFi SSID hardcoded in their firmware

### Step 2 — Find the IP addresses of both ESP32 boards

After connecting, each ESP32 prints its IP address to the serial port on boot (visible in Thonny). Alternatively, open your **phone's hotspot settings → Connected devices** — you will see all clients listed with their IP addresses. Note down the IP of each board (e.g. `10.201.212.129` and `10.201.212.180`).

### Step 3 — Update IPs in the script

Open `controller_code.py` and update:

```python
PICO_IPS = {
    0: "10.201.212.129",   # Link 0 — base of the drone
    1: "10.201.212.180",   # Link 1 — tip of the drone
}
TCP_PORT = 12345
```

Replace with the IPs you noted. Port `12345` matches the ESP32 firmware by default.

### Step 4 — Run the script

```bash
python controller_code.py
```

A large Matplotlib window will open in **SIM MODE** — no hardware connected, safe to explore the dashboard.

### Step 5 — Enable hardware mode

Click the **SIM MODE** button in the dashboard. It switches to **HW MODE** and starts two background threads connecting to both ESP32s over UDP. The status overlay shows `UDP: 2/2` when both are connected.

> ⚠️ Keep the ESC limit slider at a very low value (10–15%) when first enabling hardware mode. Increase slowly.

---

## The Physics Problem — What the Controller Solves Every Tick

Before explaining the PID, it is essential to understand the mechanical structure and what the controller actually computes.

### Drone Structure

DRACARYS is a **2-link morphing drone**. Two "arms" are connected end-to-end by an articulated joint:

```
[Motor1]---[Link 0]---[Motor2]---JOINT---[Motor3]---[Link 1]---[Motor4]
```

Each link has two brushless motors mounted on a **tilting gimbal** at its midpoint. The gimbal can tilt the thrust vector (the direction the motor pushes) in roll and pitch — this is how the drone generates lateral (horizontal) forces without tilting the whole body. The joint between the two links can yaw and pitch, allowing the drone to morph between a **bent (quadrotor-like)** shape and a **linear (elongated)** shape.

### The Desired Wrench

At every control tick, the controller uses a **desired wrench** — a 6-element vector combining force and torque:

```
u_desired = [Fx, Fy, Fz, τx, τy, τz]
```

- `Fz` — vertical force. Must equal `M × g = 2.2 × 9.81 ≈ 21.6 N` to hover, plus any altitude PID correction.
- `Fx, Fy` — lateral forces commanded by the joystick (up to ±8 N each axis).
- `τx, τy, τz` — torques about the body X, Y, Z axes, computed by the attitude PID controller to correct orientation errors.

### The Wrench Matrix W (6 × 4)

Each motor `i` produces a thrust force `f_i` (in Newtons) along a direction vector `d_i` (set by the gimbal) from a position `r_i` relative to the centre of mass (set by link geometry and IMU orientation). This contributes both a force and a torque.

For motor i:
- **Force contribution**: `f_i × d_i`
- **Moment-arm torque**: `r_i × (f_i × d_i)` — cross product of position with force
- **Reaction torque**: Each spinning rotor produces a drag torque about its spin axis equal to `K_TAU × f_i × d_i` where `K_TAU = 0.02`. Motors alternate spin direction (motors 0 and 3: +1, motors 1 and 2: −1) so the yaw torques partially cancel at equal throttle.

All four motors are stacked into a **6×4 wrench matrix W**:

```
         motor0  motor1  motor2  motor3
W  =  [   d0      d1      d2      d3   ]   ← rows 0–2: force directions
      [ r0×d0   r1×d1   r2×d2   r3×d3 ]   ← rows 3–5: torque arms
      [ + reaction torques per motor   ]
```

The total wrench delivered by the drone is:

```
u_achieved = W × [f0, f1, f2, f3]ᵀ
```

### The Convex Wrench Allocator (CVXPY / OSQP)

The job of the allocator is: given a desired wrench `u_desired` and the current `W` matrix, find the four motor thrusts `f = [f0, f1, f2, f3]` that best achieve it, subject to physical limits.

This is formulated as a **constrained quadratic optimisation problem** and solved at every tick using CVXPY with the OSQP solver:

```
Minimise:    ||W_torque × f − τ_desired||²      (minimise torque tracking error)

Subject to:  W_force × f = F_desired             (HARD: force must be exact)
             0 ≤ f_i ≤ MAX_THRUST_N              (motors can only push, not pull)
```

The force constraint is **hard (equality)** because altitude and lateral position directly depend on getting the net force right — a small error in `Fz` means the drone either climbs or falls. Torque is treated as **soft (minimised)** because small attitude errors can be corrected over subsequent control ticks.

If the hard force equality is infeasible (the requested force exceeds what all 4 motors can collectively produce), a **fallback** runs that drops the equality and minimises total weighted wrench error instead.

The output `f = [f0, f1, f2, f3]` is in Newtons. These are converted to normalised ESC values (0.0–1.0) via the per-motor calibration curve before being sent to the hardware.

### Per-Motor ESC Calibration (Skywalker 40A)

The relationship between normalised ESC command (0.0–1.0) and actual thrust produced (in Newtons) is **non-linear** — it is approximated by a quadratic fit from bench tests:

```
thrust [N] = a × esc² + b × esc + c
```

Fitted coefficients (same for all 4 motors on this airframe):
```python
a = 275.54  g/unit²  →  2.703 N/unit²
b = 749.84  g/unit   →  7.356 N/unit
c = -63.46  g        →  -0.622 N  (offset — motors produce no thrust below ESC_MIN = 0.08)
```

To go from a desired thrust back to an ESC command, the quadratic is **inverted analytically** using the quadratic formula. This inversion is done in `thrust_to_esc()`.

### Gimbal Direction Computation

The gimbal direction for each link `d_i` is derived from the desired total force `F_world_des`:

1. `F_world_des` is rotated into each link's local body frame using that link's IMU rotation matrix `R_i`
2. The local direction is decomposed into roll and pitch gimbal angles, each capped at ±45°
3. The achieved local direction (after capping) is rotated back to the drone body frame to give `d_i` for the W matrix

The gimbals are therefore **not independently commanded** — they are always computed to point thrust in whatever direction the force controller needs. The gimbal angle table in the UI shows the result of this computation.

---

## Control Algorithm — Cascaded PID

### Why a Cascaded (Nested) PID?

A single PID on attitude angle is too slow. By the time the angle error is large enough to generate a significant correction, the drone is already rotating quickly and overshoots. The standard solution for flight controllers is a **cascaded (nested) controller** with two loops:

- **Outer loop** (slow, ~25 Hz) — works on *attitude angle*. Computes "how fast should the drone rotate to fix this angle error?"
- **Inner loop** (fast, ~50 Hz) — works on *angular rate*. Computes "what torque is needed to achieve that rotation speed?"

The outer loop sets a target for the inner loop. The inner loop responds fast enough to track it. This gives damped, fast response without requiring unreasonably high gains on the angle loop.

### Outer Loop — Attitude Error on SO(3)

Rather than using Euler angles (which suffer from gimbal lock and are discontinuous at ±180°), the outer loop computes the attitude error directly on **SO(3)** — the mathematical group of 3D rotation matrices. The error is:

```
e_R = -0.5 × vee( R_des.T × R_body − R_body.T × R_des )
```

`vee(·)` extracts the three independent values from a skew-symmetric matrix. This `e_R` is a 3-vector that points in the direction the body needs to rotate, and whose magnitude is proportional to how far it needs to rotate. It is well-defined at all orientations including 180° flips, unlike Euler angle differences.

From this, an angular rate command is computed:

```
rate_cmd = Kp_outer × e_R  +  Ki_outer × ∫e_R dt
```

**Gains:**
```python
outer_kp = [0.0245, 0.545, 0.01]   # [roll, pitch, yaw]
outer_ki = [0.0,    0.0,   0.0 ]   # integral disabled on outer loop
```

Pitch has a significantly higher `Kp` (0.545) than roll (0.0245) because in the linear morphed configuration the drone is very long and pitch instability is faster and more severe. Yaw gain is very small (0.01) because yaw is the weakest axis — the reaction torques from motors are much smaller than the direct thrust forces.

The outer integral is kept at zero. Any sustained offset is handled by the inner loop's integral, avoiding the risk of the outer loop accumulating a rate-command bias over many seconds.

### Inner Loop — Rate Control (PID)

The inner loop receives the angular rate command from the outer loop and computes the corrective torque:

```
e_omega = rate_cmd − omega_measured

d/dt(e_omega) ≈ (e_omega − e_omega_prev) / dt_fast     (numerical derivative)

τ_cmd = Kp_inner × e_omega
      + Kd_inner × d/dt(e_omega)
      + Ki_inner × ∫e_omega dt
```

**Gains:**
```python
inner_kp = [0.085,  1.45,   0.102]   # [roll, pitch, yaw]
inner_kd = [0.0075, 0.0075, 0.001]
inner_ki = [1e-4,   0.0,    0.0  ]
```

The derivative term is applied on a **filtered** rate error (filter alpha = 1.0 currently means no smoothing, but the structure is in place for future noise filtering). The integral on roll (`Ki = 1e-4`) corrects slow bias caused by asymmetric motor output or weight distribution. Pitch and yaw do not need an integral because the outer loop's much stronger proportional response already handles steady offsets well.

The output `τ_cmd = [τx, τy, τz]` in Newton-metres forms the bottom three elements of `u_desired` passed into the wrench allocator.

### Altitude Controller — Why No Integral on Z?

The vertical force command is computed as:

```python
Fz = clip( M_total × g  +  Kp_z × z_err  −  Kd_z × z_derr ,  0,  80 N )

where:
  z_err  = z_target − z_measured     (altitude error in metres)
  z_derr = (z_measured − z_prev) / dt  (rate of change of altitude)
  Kp_z   = 25.0
  Kd_z   = 0.0
```

The term `M_total × g` (= 2.2 × 9.81 ≈ 21.6 N) is a **gravity feedforward** — the controller already knows it must produce at least this much force to hover, so it injects it directly without waiting for any error to build up.

**Why no integral term on Z?**

This is an intentional design choice, since there can be a substantial intended time delay between running the controller and actually flying the drone, during that time the integral term would accumulate the error and thus result in very high throttle when the drone is actually flying. 
`Kd_z` is also set to 0 for similar reasons — numerical differentiation of a noisy ultrasonic signal amplifies noise badly. A proper velocity estimate from an accelerometer or optical flow sensor would be needed to safely enable derivative action on altitude.

---

## User Interface — Complete Guide
### Left Panel — 3D View

The large 3D plot shows the drone structure in real time, updated every 3 simulation ticks (every ~30 ms display refresh).

| Element | What it represents |
|---------|--------------------|
| Orange thick line  | Link 0 arm (base link) |
| Off-white thick line | Link 1 arm (tip link) |
| Dashed orange trail  | Centre-of-mass trajectory (last 400 ticks ≈ 4 seconds) |
| Orange gimbal lines  | The bar connecting the two motors on each link, showing gimbal tilt |
| Blue circles  | Motor disc outlines (4 motors shown as small circles) |
| Blue scatter dots | Motor centre positions |

Axes run from −1.2 m to +1.2 m in X and Y, and 0 to 0.8 m in Z.
---

### Status Text Overlay (top-left of 3D view)

Updated every animation frame. Each line explained:

**Line 1:** `p=(x, y, z)   z_ultra=0.234m`
- `p` — estimated 3D position of the centre of mass in metres
- `z_ultra` — current filtered ultrasonic altitude reading from Link 1 in metres. Shows `z_ultra=---` if no valid reading is being received.

**Line 2:** `z_tgt=0.20m   z_err=+0.034m`
- `z_tgt` — current altitude setpoint from the slider
- `z_err` — signed altitude error. Positive = drone is below target. Negative = drone is above target.

**Line 3:** `Fx=+3.2N   Fy=+0.0N`
- Lateral force commands currently being applied from the joystick, in Newtons.

**Line 4:** `yaw=+12.3°   yaw_des=+162.0°   yaw_err=+149.7°`
- `yaw` — current body yaw angle extracted from the rotation matrix
- `yaw_des` — desired yaw heading (fixed at 162° in this build — the drone holds a specific facing direction)
- `yaw_err` — difference; the yaw controller works to reduce this over time

**Line 5:** `|ω|=0.043 rad/s   HW MODE`
- `|ω|` — magnitude of body angular velocity. Near zero = stable. Above ~1.0 rad/s = fast rotation.
- Mode indicator. Becomes `HW MODE  ABORTED` in red when abort is active.

**Line 6:** `IMU:2/2   CAL:2/2   UDP:2/2`
- `IMU` — how many ESP32 boards have sent at least one valid IMU packet
- `CAL` — how many IMUs report BNO055 calibration complete (sys=3, gyro=3, accel=3, mag=3)
- `UDP` — how many UDP sockets are currently open

**Line 7:** `ESC_lim=0.15`
- Current value of the ESC throttle ceiling slider

**Line 8:** `R_body=L2   L1:y=0°[-X-YZ]   L2:y=0°[-X-YZ]`
- `R_body=L2` — Link 2's IMU is the primary orientation reference for the whole body
- The bracket notation (e.g. `[-X-YZ]`) shows the axis sign correction: `-X` means the IMU X axis is negated, `-Y` means Y is negated, `Z` is kept as-is. This corrects for physical IMU mounting orientation.

**Status block colour:** Normal = orange. Red when abort is active.

---

### Telemetry Plots (centre-left, three stacked panels)

All three show the last 30 seconds of data, scrolling in real time. Orange = X axis, Blue = Y axis, Green = Z axis throughout.

**Plot 1 — Angular Velocity (rad/s),  range ±0.6**

Body angular velocity vector components in rad/s. In stable hover all three should hug zero. A spike means a disturbance hit or the controller made a large correction.

**Plot 2 — Thrust Direction d_i (mean),  range −0.2 to 1.1**

The mean of the thrust direction unit vectors across both links. In pure vertical hover: `dx ≈ 0, dy ≈ 0, dz ≈ 1.0`. When lateral force is commanded, `dx` or `dy` deviate from zero as gimbals tilt. If `dz` drops significantly below 1.0, a large portion of thrust is being redirected sideways, which reduces the effective vertical lift.

**Plot 3 — Angular Acceleration (rad/s²),  range ±2.5**

Body angular acceleration computed as `α = I⁻¹ × τ_achieved`. Large transients indicate big corrective torques being applied. Sustained large values with no oscillation damping suggests controller gains may need tuning.

---

### Gimbal Angles Table (centre panel)

Two rows, L1 (Link 0 base, orange label) and L2 (Link 1 tip, blue label). Shows the computed gimbal **roll** and **pitch** commands in degrees. These are the angles the gimbals are being told to hold — they are derived from the desired force direction, not independently set.

**Number colour (same for both roll and pitch):**

| Angle magnitude | Colour | Meaning |
|-----------------|--------|---------|
| 0° to 27° | Green | Well within safe operating range |
| 27° to 38° | Gold/Yellow | Approaching the limit — increasing |
| 38° to 45° | Orange/Red | Near the 45° hardware limit — caution |

If either angle exceeds **40°**, an **AUTO-ABORT** triggers: all motors cut instantly and gimbals return to 90°. The number going red is the visual warning just before this happens.

---

### ESC Throttle Table (right-centre panel)

Two rows, L1 and L2. Each shows **ESC1** and **ESC2** values for that link as a decimal from 0.000 to 1.000.

Behind each number is a **horizontal fill bar** that shows `throttle / ESC_limit` (i.e. how much of the available ceiling is being used):

| Bar fill | Colour | Meaning |
|----------|--------|---------|
| 0% – 60% of ceiling | Green | Plenty of headroom |
| 60% – 85% of ceiling | Gold | Getting close to ceiling |
| 85% – 100% of ceiling | Orange/Red | At or near the hard cap |

A bar reaching 100% means the controller wanted more thrust but is being hard-clipped by the ESC limit slider. If this happens on multiple motors simultaneously, the desired wrench cannot be achieved and control degrades — raise the ESC limit slider carefully or reduce the altitude setpoint.

---

### Right-Side Buttons

**`Bend → Linear`** — starts the 10-second morphing sequence from the bent (quadrotor) shape to the linear (elongated) shape. Only active when `Shape: BENT`. The joint servo on Link 1 interpolates from `q = [0°, 0°]` to `q = [0°, 80°]` over the morph duration.

**`Linear → Bend`** — reverses the morph, only active when `Shape: LINEAR`.

**Morph status box:**

| Text shown | Colour | State |
|------------|--------|-------|
| `Shape: BENT ⌐` | Green | Stable bent configuration |
| `Morphing → Linear` | Gold | Transition in progress |
| `Shape: LINEAR ─` | Blue | Stable linear configuration |
| `Morphing → Bent` | Gold | Transition in progress |

**`SIM MODE` / `HW MODE`** — toggles between simulation and hardware. In SIM MODE the physics integrator runs freely with no hardware. In HW MODE the two background threads connect to the ESP32s and real IMU/ultrasonic data is used. After DISCONNECT is pressed, this button locks to `LOCKED` — restart the script to reconnect.

**`ABORT`** (dark red) — **emergency motor cut**. Immediately sets all motor commands to zero and returns all gimbals to 90° (neutral). Label changes to `ABORTED — click to reset`. Abort also triggers automatically if any gimbal angle exceeds 40°. While aborted, the status overlay turns red.

**`DISCONNECT`** (dark yellow) — cleanly closes all UDP sockets to both ESP32 boards and permanently locks hardware mode for this session. Use before powering down hardware.

---

### Altitude Slider (bottom-centre)

Sets the **altitude setpoint** from 0.0 m to 0.5 m. The altitude PID computes the vertical force needed to hold the drone at this height as measured by the ultrasonic sensor. Start at 0.0, then slowly raise to 0.05–0.10 m for first hover tests. The green fill colour tracks the setpoint visually.

---

### ESC Limit Slider (above altitude slider)

A **hard throttle ceiling** applied to every motor. No motor will exceed this fraction of its maximum regardless of what the controller requests.

| Value | Effect |
|-------|--------|
| 0.00 | All motors cut — drone will not fly |
| 0.08–0.10 | Minimum for motor spin-up, arming, and direction checks |
| 0.15–0.25 | Typical range for initial ground tests |
| 0.50 | About half the total thrust available |
| 1.00 | Full range — only when confident in system |

This is your **primary safety tool** during testing. Always start low and raise in small increments while watching the ESC bar colours.

---

### Joystick Pad (bottom-right)

A circular pad with a large orange dot showing the current joystick position.

- **Click and drag** inside the circle to apply lateral force
- **Release** to return to centre (zero force)
- Outer ring = maximum force (±8 N)
- Inner ring at 0.5 radius = half force
- **Deadzone**: the inner 12% of radius produces zero force, preventing drift from imprecise clicks
- **Square scaling** outside the deadzone: `F = MAX_FXY × ((|input| − 0.12) / 0.88)²` — small movements near the dead zone give gentle forces; pushing to the rim gives maximum force

**Axis labels:**
- `+Fx (fwd)` — top, drone moves forward
- `-Fx (back)` — bottom, drone moves backward
- `+Fy / -Fy` — right/left lateral

**Keyboard (when Matplotlib window is focused):**

| Key | Force |
|-----|-------|
| `W` | +Fx forward |
| `S` | −Fx backward |
| `D` | +Fy right |
| `A` | −Fy left |

Keys are binary (full force or zero), unlike the analog joystick pad.

---

## Log Files

Every run creates a timestamped log in the same directory as the script:

```
dracarys_log_YYYYMMDD_HHMMSS.txt
```

Each tick records: desired and achieved wrenches, per-motor thrust requests and after-clipping values, gimbal roll/pitch angles for both links, ESC values with equivalent PWM widths in microseconds, and all UDP packets transmitted to and received from each ESP32. Useful for post-flight analysis and PID tuning.

---

## Key Physical Parameters Reference

| Parameter | Value | Description |
|-----------|-------|-------------|
| `L` | 0.45 m | Length of each link |
| `gimbal_L` | 0.18 m | Gimbal arm span (motor-to-motor on one link) |
| `link_mass` | 1.1 kg | Mass of each link |
| `M_total` | 2.2 kg | Total drone mass (2 links) |
| `g` | 9.81 m/s² | Gravitational acceleration |
| `dt` | 0.01 s | Control loop timestep (100 Hz) |
| `MAX_FXY` | 8.0 N | Maximum lateral force from joystick |
| `Kp_z` | 25.0 | Altitude proportional gain |
| `Kd_z` | 0.0 | Altitude derivative gain (disabled — sensor too noisy) |
| `GIMBAL_ABORT_DEG` | 40.0° | Gimbal angle threshold for auto-abort |
| `MORPH_DURATION` | 10.0 s | Time to complete a full shape morph |
| `K_TAU` | 0.02 | Reaction torque coefficient (Nm per N of thrust) |
| `ESC_MIN` | 0.08 | Minimum ESC value (motors stall below this) |
| `ULTRASONIC_LINK` | 1 | Which link's ultrasonic is used for altitude feedback |
| `BODY_IMU_LINK` | 1 | Which link's IMU is the primary body orientation reference |
