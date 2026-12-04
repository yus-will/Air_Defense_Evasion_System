# Air_Defense_Evasion_System

[![ROS 2 Jazzy | Humble](https://img.shields.io/badge/ROS_2-Jazzy_%7C_Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![ArduPlane / MAVROS](https://img.shields.io/badge/Autopilot-ArduPlane_%2B_MAVROS-0B6FA4)](https://ardupilot.org/plane/)
[![Python](https://img.shields.io/badge/Python-%3E%3D3.10_Zero--Dep_Planner-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](./LICENSE)

**Additive ROS 2 Dynamic Air-Defense / No-Fly Zone Avoidance Layer using Any-Angle Theta\* + Hysteresis Path Planning, GCS Status Bridge, and Desktop Zone Editor for Autonomous Fixed-Wing Fighter UAVs.**

---

## Why This Project Exists (Ecosystem Gap)

In multi-UAV fixed-wing aerial robotics competitions (such as the **TEKNOFEST Fighter UAV / Savaşan İHA** challenge, developed here as part of the **Alaz UAV** architecture), autonomous aircraft must stay clear of dynamically activated circular Air-Defense / No-Fly Zones (*HSS*) while still executing waypoint navigation or leader-follower pursuit (`takip_ws` / `ucak_takip_ws`).

However, fixed-wing engineering teams run into two recurring bottlenecks when implementing dynamic zone evasion:
1. **Standard ROS 2 navigation stacks target ground/multirotor kinematics:** Heavy indoor stacks such as `Nav2` assume holonomic or slow-turning platforms, while naive grid `A*` produces jagged `45°`/`90°` zig-zags and left/right side-switching oscillations around symmetric circular obstacles that destabilize fixed-wing `ArduPlane` L1/roll controllers.
2. **Coupling safety detours into mission controllers breaks modularity:** Hard-coding zone-avoidance geometry inside leader-follower pursuit (`uav_takip_node`) or mission state machines forces teams to fork working flight controllers and entangles mission intent (*"where do I want to fly?"*) with safety validation (*"is that path safe, and what is the closest flyable alternative?"*).

**`Air_Defense_Evasion_System` (`hss_kacinma`)** solves both bottlenecks as an isolated, additive ROS 2 layer inside [`src/hss_kacinma`](./src/hss_kacinma/README.md):
* **`hss_theta_star.py`** — Pure-Python, zero-ROS-dependency **any-angle Theta\* path planner** over dynamically bounded corridor grids (with automatic cell coarsening above `40,000` cells so `1 Hz` replanning never stalls) combined with a **path-deviation hysteresis penalty** that locks side selection around symmetric threat zones without relaxing hard obstacle checks.
* **`hss_bolge.py`** — WGS84-to-local-equirectangular (`East, North` meters) zone geometry model (`HssBolgesi`, `HssDurumu`) supporting configurable raw competition radius (`yaricap_m`) plus an independent safety margin (`guvenlik_payi_m`) for GPS error and fixed-wing turn radius, with point-inclusion and line-segment intersection checks.
* **`hss_kacinma_node.py`** — Safety-critical ROS 2 node supporting **two mission modes under one unified algorithm** (static waypoint avoidance and live pursuit trail-slot avoidance), publishing `5 Hz` breach/risk diagnostics (`hss_kacinma/durum`) and a `1 Hz` single lookahead `NavSatFix` setpoint (`seyir_hizi_mps / replan_hz` ahead along the safe route on `hss_kacinma/onerilen_hedef`).
* **`hss_ui_koprusu.py` & `hss_bolge_duzenleyici.py`** — Decoupled GCS status subscriber bridge (keeping UI transport failures isolated from flight safety) and a zero-dependency `Tkinter` desktop GUI for managing `hss_bolgeleri.json` on the flight line.

---

## Architecture

```mermaid
flowchart LR
    subgraph MAVROS["ArduPlane SITL / Pixhawk + MAVROS"]
        GPS["Own UAV GPS\n(/uav1/mavros/global_position/global)"]
        AP["Downstream Waypoint / Pursuit Consumer\n(takip_ws / ArduPlane Guided)"]
    end

    subgraph MISSION["Mission & Pursuit Layer (takip_ws)"]
        PURSUIT["uav_takip_node / Mission Params\n(Moving Trail-Slot or Fixed Waypoint)"]
    end

    subgraph HSS["hss_kacinma Safety Layer (hss_ws)"]
        CFG["config/hss_bolgeleri.json\n(Active Zones + Safety Margin)"]
        NODE["hss_kacinma_node.py\n5 Hz Risk Check + 1 Hz Replan"]
        THETA["hss_theta_star.py\nAny-Angle Theta* + Hysteresis"]
        CFG -->|"Load at startup"| NODE
        NODE <-->|"Corridor grid + previous path"| THETA
    end

    subgraph TOOLS["Operator & GCS Tooling"]
        GUI["hss_bolge_duzenleyici.py\n(Tkinter Zone Editor)"]
        BRIDGE["hss_ui_koprusu.py\n(GCS Telemetry Bridge)"]
    end

    GPS -->|"NavSatFix (Sensor QoS)"| NODE
    PURSUIT -->|"hedef_navsat_topic (NavSatFix)"| NODE
    GUI -->|"Edit & Save JSON"| CFG
    NODE -->|"hss_kacinma/onerilen_hedef\n(Single lookahead NavSatFix)"| AP
    NODE -->|"hss_kacinma/durum\n(5 Hz JSON String)"| BRIDGE
    NODE -.->|"hss_kacinma/onerilen_hedef"| BRIDGE
```

---

## Quickstart

### 1. Build the Workspace & Run Unit Tests
Requires **ROS 2 Jazzy** (or Humble) and `colcon`, while the core Theta\* unit tests also run standalone in pure Python (`>= 3.10`):

```bash
# Build and test as a ROS 2 workspace
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select hss_kacinma

# Or run the zero-ROS pure-Python Theta* + hysteresis test suite directly
PYTHONPATH=src/hss_kacinma python3 -m pytest src/hss_kacinma/test/test_hss_theta_star.py -v
```

### 2. Launch Avoidance Layer (Fixed Waypoint or Live Pursuit Mode)

```bash
source install/setup.bash

# Fixed Waypoint Avoidance (DUZ KACINMA): avoids active HSS zones toward a fixed lat/lon target
ros2 launch hss_kacinma hss_kacinma.launch.py \
    own_navsat_topic:=uav1/mavros/global_position/global \
    duz_hedef_lat:=<lat> duz_hedef_lon:=<lon>

# Live Pursuit Avoidance (TAKIP KACINMA): avoids active HSS zones toward tracker trail-slot topic
ros2 launch hss_kacinma hss_kacinma.launch.py \
    own_navsat_topic:=uav1/mavros/global_position/global \
    hedef_navsat_topic:=uav_takip/predicted_waypoint
```

### 3. Edit Air-Defense Zones (Desktop GUI)
Manage zone coordinates, safety margins, and active/inactive toggles in `config/hss_bolgeleri.json` without hand-editing JSON:

```bash
ros2 run hss_kacinma hss_bolge_duzenleyici
```

---

## ROS 2 Interfaces & Parameters

### Topics
| Topic | Type | Rate / QoS | Role |
| :--- | :--- | :--- | :--- |
| `uav1/mavros/global_position/global` *(configurable)* | `sensor_msgs/NavSatFix` | Sensor Data QoS | Subscribed: own UAV WGS84 position |
| `<hedef_navsat_topic>` *(optional)* | `sensor_msgs/NavSatFix` | Sensor Data QoS | Subscribed: moving pursuit target (`TAKIP KACINMA` mode) |
| `hss_kacinma/durum` | `std_msgs/String` (JSON) | `5.0 Hz` (depth `10`) | Published: `guvenli`, `ihlal_edilen`, `risk_altinda`, `en_yakin_mesafe_m` |
| `hss_kacinma/onerilen_hedef` | `sensor_msgs/NavSatFix` | `1.0 Hz` (depth `10`) | Published: single lookahead safe waypoint (`wgs84`) |

### Node Parameters (`hss_kacinma_node`)
| Parameter | Default | Purpose |
| :--- | :--- | :--- |
| `bolgeler_dosyasi` | `config/hss_bolgeleri.json` | Path to JSON file defining threat zones (`merkez_lat`, `merkez_lon`, `yaricap_m`, `guvenlik_payi_m`, `aktif`) |
| `own_navsat_topic` | `uav1/mavros/global_position/global` | Own aircraft `NavSatFix` input topic |
| `hedef_navsat_topic` | `""` | Moving target topic; empty string selects `DUZ KACINMA`, non-empty selects `TAKIP KACINMA` |
| `duz_hedef_lat` / `duz_hedef_lon` | `nan` | Fixed target latitude/longitude used when `hedef_navsat_topic` is empty |
| `durum_hz` | `5.0` | Frequency (`Hz`) for publishing `hss_kacinma/durum` risk/breach checks |
| `replan_hz` | `1.0` | Frequency (`Hz`) for Theta\* route replanning and `onerilen_hedef` publication |
| `seyir_hizi_mps` | `15.0` | Cruise speed (`m/s`) used to place the lookahead setpoint (`seyir_hizi_mps / replan_hz`) |
| `hucre_m` / `pay_hucre` | `15.0` / `3` | Theta\* grid resolution (`m`) and corridor padding (auto-coarsened above `40,000` cells) |
| `histerezis_aktif` / `histerezis_agirligi` | `true` / `0.35` | Prevents symmetric-obstacle side-switching oscillation between replan cycles |

### Integration Status
`hss_kacinma_node`, `hss_theta_star`, unit tests, and `hss_bolge_duzenleyici` are complete and verified. By architectural design, two integration interfaces remain intentionally decoupled pending downstream decisions: the active consumer hook inside `takip_ws` (`uav_takip_node` subscribing to `hss_kacinma/onerilen_hedef`) and the external HTTP/WebSocket transport inside `hss_ui_koprusu`.

---

## Türkçe Özet

**Alaz İHA** projesi kapsamında TEKNOFEST Savaşan İHA yarışması için geliştirilen, mevcut takip sistemini (`takip_ws` / `ucak_takip_ws`) değiştirmeden yanında çalışan **eklemeli HSS (Hava Savunma Sistemi) kaçınma katmanı**:

* **Çekirdek Kaçınma (`hss_kacinma_node.py` & `hss_theta_star.py`):** Sabit kanat uçağın uçabileceği az köşeli rotalar üreten **ızgara tabanlı Theta\* (any-angle)** algoritması ve simetrik engellerde sağ/sol salınımını engelleyen **histerezis** cezası ile hem sabit waypoint (**DÜZ KAÇINMA**) hem de hareketli takip hedefi (**TAKİP KAÇINMA**) için her replan turunda tek bir güvenli ileri hedef (`hss_kacinma/onerilen_hedef`) üretir.
* **Operatör ve YKİ Araçları (`hss_bolge_duzenleyici.py`, `hss_ui_koprusu.py`):** `hss_bolgeleri.json` dosyasını düzenlemek için bağımsız Tkinter arayüzü ve emniyet katmanını UI taşıma katmanından ayıran köprü düğümü içerir.
* **Hızlı Test:** `PYTHONPATH=src/hss_kacinma python3 -m pytest src/hss_kacinma/test/test_hss_theta_star.py -v`
* **Detaylı Paket Dokümantasyonu:** Tüm mimari notlar ve karar gerekçeleri için [`src/hss_kacinma/README.md`](./src/hss_kacinma/README.md) dosyasına bakın.

---

## License

Released under the [MIT License](./LICENSE).
