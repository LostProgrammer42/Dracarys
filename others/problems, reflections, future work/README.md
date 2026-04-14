# Reflections — DRACARYS Team TUE-02

**EE344: Electronic Design Lab 2026 | IIT Bombay**

---

## Overview

This document is an honest account of what we learned, what went wrong, how we adapted, and what we would do differently. We are writing this because we believe the documentation of failures and pivots is at least as valuable as documenting what worked — and in the reference project's documentation that we found focused almost entirely on the successes, leaving us without the context we needed at the start. We are trying not to repeat that. Also, during teh course of the project, at multiple times, we realised we had independently arrived at essentially the same structure the researchers had used (in the reference). We were on the same path, just a few years behind. That was one of the more satisfying realisations of the project

---

## Technical Learnings

### Understanding the Control Algorithm

The biggest technical challenge of the first half of the course was not hardware — it was understanding what the flight controller needed to do. We had access to the original DRAGON research paper as a reference, but the mathematical formulation (SO(3) attitude control, wrench matrix allocation, convex optimisation) was far beyond what we had encountered in coursework. We spent significant time trying to read and decode it, and there was a point where we stepped back from the paper entirely and tried to reason about the problem from first principles.

What surprised us was that when we eventually built our own controller — starting from a basic PID on angles, then moving to a cascaded PID on SO(3) error, then adding the convex wrench allocator: that the algorithm is not arbitrary, it is the natural answer to the physics of the problem.

### The Hardware Took Far Longer Than Expected

The first half of the project was dominated by hardware problems, and we consistently underestimated how long each one would take to resolve. A partial list of what we dealt with:

**Raspberry Pi Pico manufacturing defects** — Multiple Pico W boards had internal shorts between 3V3/GND or Vin/GND, which we only discovered after an ESC caught fire. The internal short was bridging the BEC output of the ESC directly to ground. We lost time before understanding what was happening, and the investigation required us to trace the fault from the fire back through the power distribution to the Pico itself. We replaced all Picos with ESP32-S3 boards which have the same footprint and more reliable power regulation.

**IMU placement and WiFi interference** — After switching to the ESP32-S3, we discovered that our perfboard layout placed the BNO055 IMU directly next to the ESP32's onboard antenna. The IMU was suppressing WiFi signal to the point where we could not receive sensor data simultaneously with a WiFi connection. This required redesigning the PCB to move the IMU to the opposite end of the board. We had not considered antenna keep-out zones when doing the original layout.

**ESC quality and fire** — During flight testing, an ESC from a local supplier (Gala Electronics) caught fire after an abort command dropped throttle from 0.7 to 0 suddenly. We had to use a fire extinguisher. Post-incident investigation showed the ESC was drawing 25–29A under normal operation — nearly at its rated limit of 30A — and had poor thermal management. We benchmarked it against ESCs from a previous year's project and the difference was stark. We switched to Skywalker 40A ESCs, which solved both the heating and the current draw issue. The lesson: for safety-critical actuators, do not buy from untested local suppliers to save cost.

**Propeller selection** — We initially used 2-blade propellers, which required around 90% throttle just to lift off, leaving almost no headroom for the control algorithm to make corrections. After thrust measurements and some research, we switched to 3-blade propellers, which increased single-rotor thrust from ~450g to ~900g and brought the hover throttle down to around 70%, giving the controller meaningful room to work.

**Communication latency** — The control loop was intended to run at 50 Hz. Early measurements showed it was effectively running at around 5 Hz due to the communication round-trip time. The root causes were: the RPi Pico's WiFi being routed through an external router (adding latency), the single-core architecture blocking the network loop during sensor reads, and TCP's connection overhead. We solved this through a combination of: switching to a mobile hotspot (reduced latency from ~120 ms to ~20 ms), moving to dual-core architecture on the ESP32 (sensor reads on Core-1, networking on Core-0), and switching from TCP to UDP (eliminated connection state overhead). The control loop now runs at approximately 50 Hz.

**Ultrasonic sensor noise** — The HC-SR04 gave frequent spike readings, particularly when the drone was tilted. We implemented two filters: a threshold check that rejects new readings if they differ from the previous by more than 1 cm, and a low-pass filter for normal readings. These helped significantly, but the fundamental limitation of a single ultrasonic sensor measuring altitude on a tilting platform remains an open problem.


### Control Tuning — What We Got Wrong

Our approach to control tuning during early flight tests was wrong in a specific way: we tried to get the drone to fly first and tune later. We would run a flight test, notice instability, and attribute it to hardware. In reality, we had not tuned the PID constants at all before the first few flight tests. The aggressive default gains were commanding one motor to 30% throttle in response to small tilts — this was not a hardware problem, it was a gains problem.

After switching to two links, we adopted a more structured tuning approach: constrain one degree of freedom at a time using physical test rigs (the rod setups shown in the prototype photographs), tune roll first, then pitch, then altitude, then deal with their interaction. This methodical approach produced significantly better results than open-air testing before any tuning.

The remaining challenge is the coupling between roll and yaw. Because of how the gimbal and motor geometry works on this platform, independently tuning roll and yaw is non-trivial. Our attempt to decouple them by flipping the spin direction of two diagonally opposite rotors was only partially successful.

---

## Team Management Learnings

### Task Dependency and Uneven Load

The most honest thing we can say about team management is that we had an uneven load distribution problem for a significant part of the course. A disproportionate amount of the critical path work — particularly the control algorithm, ESP32 firmware, and debugging sessions — depended on one or two specific team members being available. When those members were unavailable or occupied with other coursework, the project stalled.

We did not resolve this perfectly. What we did do — which helped — was reorganise into pairs assigned to specific subsystems. One pair owned hardware and mechanical redesigns. One pair owned embedded firmware. One person was primarily responsible for the control algorithm. Once the work was clearly scoped per person rather than being collectively "everyone's job", blockers became more visible and easier to unblock.

### Parallel vs Sequential Work

Early in the project, we were too sequential — waiting for hardware to be validated before starting software, waiting for the controller to be written before thinking about testing setups. A significant part of the delay in reaching flight testing was this sequential pipeline. By the midpoint of the course, we started running hardware development and software development in parallel more deliberately, which accelerated progress.


---

## What Worked Well

- The decision to build a fully custom flight controller rather than using an off-the-shelf autopilot was the right call for understanding the system deeply. We now understand every part of the control stack.
- Switching to dual-core execution on the ESP32 was a clean architectural solution to the latency problem. Once implemented, the 50 Hz loop target became achievable.
- The structured test rig setups (roll rig, two-rod rig, one-rod rig, shape transformation test) were valuable. Testing in constrained setups first — rather than open-air from the beginning — saved hardware and gave cleaner data for tuning.
- The PCB design process, despite the issues encountered, was a genuine learning experience. Understanding antenna keep-out zones, power plane capacitance, and fabrication tolerances (why we used PCBPower rather than the IITB lab for the SOT563-package IC) were concrete, transferable skills.

## What Did Not Work

- Sourcing components from untested local suppliers for safety-critical parts (ESCs). The fire was the consequence.
- Trying to fly before tuning. Every flight test done with untuned gains was time spent learning what we already should have known.
- Not identifying the Pico internal short-circuit issue earlier. The fault was subtle (it only manifested under load through the ESC BEC) but the consequences were serious.
- The roll-yaw decoupling attempt by flipping rotor spin directions. It changed the dynamics in ways we had not fully modelled and the coupling persists.

---

## Key Takeaways

1. **Document your failures more carefully than your successes.** The failure record is what helps the next person.

2. **Tune before you fly.** Structured, constrained testing with one degree of freedom at a time is far more productive than open-air testing with untuned gains.

3. **Hardware quality matters for safety-critical parts.** Saving ₹500 on ESCs is not worth it when the consequence is a fire.

4. **Understand your communication architecture before it becomes a bottleneck.** We lost multiple weeks to a 5 Hz control loop that could have been caught earlier with basic latency measurements.

5. **The algorithm follows from the physics.** If you understand what forces and torques a multi-rotor system needs to produce, the structure of the controller — cascaded PID, wrench allocation, gimbal direction computation — follows naturally. The research paper was describing the physics, not inventing arbitrary machinery.

6. **A project that almost fails and then recovers teaches more than one that goes smoothly.** We had a moment — multiple flight tests in, drone in pieces, ESC fire, IMU issues, coupling problems — where the team genuinely felt it was not going to work. Switching to a two-link system, rebuilding the firmware architecture, and re-approaching the control tuning methodically is what got us to a working demonstration. That pivot was the most valuable technical and team experience of the course.

---
### Future Work

#### 1. Completing PID Tuning for Stable Free Flight

This is the most immediate and highest-priority next step. The hardware and control stack are in place; what is required is a structured tuning process.

The recommended approach is to continue using the constrained test rig methodology that proved effective during the course — isolate one axis at a time, tune that axis to stability, then introduce coupling. Specifically: tune altitude (Z) first using only throttle, then roll, then pitch, then deal with the roll-yaw interaction last. 

The roll-yaw coupling is the hardest remaining problem. One technically grounded approach is to model the coupling term explicitly, treating the gyroscopic reaction torque from the tilted rotors as a known disturbance and feeding it as a feedforward term into the yaw controller rather than trying to reject it purely through feedback. This requires characterising the coupling empirically across a range of gimbal angles and encoding it into the controller as a lookup table or polynomial fit.

The derivative term on the altitude axis is currently disabled because of HC-SR04 noise. Enabling it requires a better sensor (see below), which would allow the controller to respond to altitude rate rather than just altitude error, significantly improving descent stability.

#### 2. Extending to Four Links

The wrench matrix in controller_code.py is constructed by stacking per-link force and torque contributions. Adding a third and fourth link requires: replicating the link hardware (one more PCB, ESC pair, motor pair, gimbal, and servo per link), manufacturing additional joint connectors and end rings, and updating the link count parameter in the controller. The inter-link joint servo commands and the wrench matrix dimensions scale automatically with the link count parameter; no structural change to the algorithm is needed.

The primary new challenge at four links is joint stiffness and structural rigidity. At two links, the inter-link joint load is modest. At four links, the outermost links are being stabilised through a longer mechanical chain, which amplifies any compliance or backlash in the joint servos. Using metal-gear servos (e.g. MG996R or higher torque equivalents) at each joint, rather than plastic-gear servos, would significantly reduce this problem. It is also worth revisiting the joint connector geometry to reduce the moment arm between the servo output shaft and the link centre of mass.

#### 3. Structural Hardening and Propeller Guards

Several flight tests during the course resulted in propeller strikes against test rig rods, tether cables, or the ground during hard landings. Each strike either cracked a propeller blade or severed a wire routed along the arm. Both failure modes are recoverable but cost time.

Printed propeller guards — simple annular rings around each rotor, printed in PETG for impact resistance — would absorb most of these strikes without transmitting force to the motor shaft. The guard geometry needs to clear the propeller tip by at least 5 mm and be mounted rigidly to the arm to avoid resonance at rotor frequencies.

Wire routing is the other practical improvement. Currently, motor and ESC wires run along the outside of the arm and are secured with cable ties. Routing them through a channel printed into the arm structure (or through braided sleeving fixed along the arm underside) would make them significantly more resilient to propeller contact.

These are low-cost, low-complexity improvements that would meaningfully improve the reliability and repeatability of flight testing — which is ultimately what enables the higher-priority work above to proceed faster.