# PCB Testing — README

This document describes the physical testing performed on the final PCB to verify the performance of the power regulation stage under real-world conditions.

---

## Purpose

After PCB fabrication, the board was tested to validate that the power IC and surrounding components behave as designed. The primary test performed was **line regulation** — measuring how well the output voltage holds steady as the input voltage varies across its expected operating range.

This testing bridges the gap between the WeBench simulation (see `WEBENCH_SIM_README.md`) and actual deployment on the drone.

---

## Equipment Used

| Equipment | Role |
|---|---|
| Keithley Programmable Power Supply | Controlled, swept input voltage source |
| Power Resistor — 2.2 Ω | Load resistor to draw current from the output |
| Multimeter | Output voltage measurement |

---

## Test Setup

1. Connect the Keithley power supply to the PCB input terminals.
2. Connect the **2.2 Ω power resistor** across the PCB output as the load.
3. Connect the multimeter probes across the output terminals to measure Vout.
4. Sweep the input voltage from **9.5 V to 12 V** in steps using the Keithley supply.
5. Record the output voltage at each input step.

> ⚠️ Ensure the power resistor is rated for sufficient wattage before applying power. At Vout = 6.48 V across 2.2 Ω, the dissipated power is approximately **19 W** — use an appropriately rated resistor and allow for adequate cooling during the test.

---

## Test Performed — Line Regulation

**Line regulation** measures the ability of the voltage regulator to maintain a constant output voltage despite changes in input voltage. A well-regulated supply will show minimal Vout variation across the entire input range.

### Input Range

| Parameter | Value |
|---|---|
| Minimum input voltage tested | 9.5 V |
| Maximum input voltage tested | 12.0 V |
| Target output voltage | 6.48 V |
| Load resistance | 2.2 Ω |

### Expected Behaviour

A well-designed boost/buck regulator should hold Vout ≈ 6.48 V with only a small deviation (typically < 1–2%) across the full 9.5 V – 12 V input range. Any significant droop or rise in Vout with changing Vin would indicate a problem with the feedback network or compensation components.

---

## Results

The line regulation results are plotted in the graph file:

📊 **`line_testing`** — Plot of Vout (V) vs Vin (V) across the 9.5 V to 12 V input sweep.

Refer to this graph for the measured output voltage at each input step and to assess the regulation quality of the PCB.

---

## Folder Structure

```
PCB_Testing/
└── line_testing       ← Graph: Vout vs Vin across 9.5V–12V input sweep
```

---

## Key Takeaways

- Line regulation testing on real hardware confirms (or flags deviations from) the WeBench simulation results.
- The Keithley supply provides a precise, repeatable input sweep, removing variability from a bench power supply.
- The 2.2 Ω load draws a representative current, ensuring the regulator is tested under load rather than open-circuit — which would give an optimistically clean result.
- Any discrepancy between the simulated Vout (6.48 V) and the measured Vout should be investigated at the feedback resistor network before the PCB is cleared for drone integration.

---

## References

- WeBench Simulation README — `WEBENCH_SIM_README.md`
- PCB schematic and layout — refer to PCB design files in the PCB folder.
- Firmware/Code README — for downstream power rail usage and acceptable voltage ranges.
