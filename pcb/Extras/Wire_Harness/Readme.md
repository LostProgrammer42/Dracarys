# Y-Splitter Wire Harness — Dual ESC Battery Distribution

![Perfboard Top View](Wire_Harness.jpeg)
## Overview

This wire harness connects a **single battery** to **two ESCs simultaneously**, forming a Y-shaped power splitter for both the positive and negative rails. Two separate harnesses were fabricated — one for each polarity — terminating in the appropriate connector type for each ESC.

The harness is designed for high-current applications, rated to carry up to **100A** continuous.

---

## Harness Specifications

| Parameter | Value |
|---|---|
| Configuration | Y-splitter (1 battery → 2 ESCs) |
| Max Current Rating | 100A |
| Wire Type | Thick gauge, high-strand-count silicone wire |
| Battery-Side Connector | XT60 |
| ESC-Side Connector | XT60/Dean-T (Depending on ESC) |

---

## Topology

```
                    ┌─── [XT60/Dean-T Female] ──► ESC 1
[XT60 Male] ───────┤
  (Battery)         └─── [XT60/Dean-T Female] ──► ESC 2

(Repeated for both red + black wires)
```

Each Y-junction joins three wire ends: one from the battery connector and one each going to the two ESC connectors.

---

## Fabrication Process

### 1. Wire Stripping
All three wire ends at the Y-junction were stripped to expose sufficient bare conductor for a solid mechanical twist.

### 2. Twist Joint
The three stripped ends were **twisted tightly together** by hand to create a mechanically stable, low-resistance junction before soldering. Twisting before soldering ensures the wires cannot shift during the soldering process and that current has multiple parallel conduction paths through the joint.

### 3. Flux Application
**Solid flux** was applied generously to the twisted joint. Flux removes surface oxidation from the wire strands and connector pads, ensuring the molten solder wets and flows into the joint fully rather than beading on the surface. This is especially important for thick, high-strand-count wire where incomplete penetration leads to cold joints.

### 4. Soldering
A **high-power soldering iron** (suitable for thick wire) was used to heat the joint. A standard iron lacks sufficient thermal mass for large-gauge wire — the wire acts as a heatsink and prevents the joint from reaching proper soldering temperature, resulting in a cold joint. The high-power iron brings the entire twisted bundle up to temperature quickly so the solder flows fully into all strands.

### 5. Heat Shrink — Double Layer
Two layers of heat shrink tubing were applied over each joint:

- **Inner layer:** Sized to fit snugly over the solder joint, providing primary electrical insulation.
- **Outer layer:** Larger diameter, extending further along the wire on both sides of the joint for mechanical strain relief and a secondary insulation barrier.

The double layer ensures that even if the inner layer is nicked or stressed, no bare conductor is exposed — preventing shorts between the positive and negative harnesses, which at 100A capability would be immediately destructive.

---

*Part of the DRACARYS drone power system. Works in conjunction with the DRACARYS PDB and the Flight Controller Perfboard.*