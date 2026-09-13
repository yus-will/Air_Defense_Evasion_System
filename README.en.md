# hss_ws — HSS (Air Defense) Avoidance Layer

[🇹🇷 Türkçe](README.md) | [🇬🇧 English](README.en.md)

`hss_ws` is the ROS 2 workspace holding the **HSS (Hava Savunma Sistemi /
Air Defense System) avoidance** subsystem of the Alaz UAV project. During
competition, threat/no-fly zones can be activated on the field, and the
aircraft must avoid them while still continuing to execute its mission
(normal waypoint navigation, or the leader-follower tracking behavior
implemented in `takip_ws` / `ucak_takip_ws`).

This workspace does not replace or fork the tracking system. It is a
separate, **additive layer**:

```text
takip_ws / ucak_takip_ws   -->  "where do I want to fly next?"
hss_kacinma (hss_ws)       -->  "is that safe? if not, what's the closest
                                 safe alternative?"
```

## Contents

Main package: [`src/hss_kacinma`](src/hss_kacinma/README.md)

- **hss_kacinma_node** — the core avoidance node. Checks the aircraft's
  current position and intended target/waypoint against active HSS zones,
  and produces a safe alternative when a conflict is detected.
- **hss_ui_koprusu** — a bridge node exposing zone and avoidance status for
  the GCS/UI side.
- **hss_bolge_duzenleyici** — a simple Tkinter tool for managing HSS zones.

Algorithm: grid-based **Theta*** (any-angle A*) with hysteresis (to prevent
side-switching oscillation around symmetric obstacles). See the package
README for details.

## Build

```bash
cd ~/hss_ws
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select hss_kacinma
```

## Status

`hss_kacinma_node` and the `hss_theta_star` algorithm are working and
tested. The integration point with `takip_ws` and the UI export method are
not yet decided (see the "Not yet decided" section in the package README).
