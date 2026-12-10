<div align="center">

# Huitzilin Aerospace — ESP32 Hardware-in-the-Loop (HITL) Quadrotor Simulation Framework

**A low-cost, reproducible Hardware-in-the-Loop architecture closing a real-time 100 Hz dual-core FreeRTOS attitude-control loop on sub-$5 ESP32 silicon against ROS 2 Jazzy and Gazebo Sim (DART) dynamics via an isolated binary UART protocol.**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Sim](https://img.shields.io/badge/Gazebo-Sim_(DART)-F58113?style=for-the-badge&logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![ESP-IDF v6.0.2](https://img.shields.io/badge/ESP--IDF-v6.0.2-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://docs.espressif.com/projects/esp-idf/)
[![FreeRTOS Dual-Core](https://img.shields.io/badge/FreeRTOS-Dual--Core_Pinned-00979D?style=for-the-badge)](src/firmware/pid/main/main.c)
[![Control Loop](https://img.shields.io/badge/Control_Loop-100_Hz-2EA44F?style=for-the-badge)](#experimental-benchmarks-and-validation-results)
[![Static DRAM](https://img.shields.io/badge/Static_DRAM-13.4_kB_(7.4%25)-0969DA?style=for-the-badge)](#firmware-memory-footprint)
[![HRFEST 2026](https://img.shields.io/badge/HRFEST_2026-Accepted_(Withdrawn)-6E5494?style=for-the-badge)](#research-context-citation-and-license)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue?style=for-the-badge)](LICENSE)

[Overview](#overview-and-motivation) •
[Key Results](#experimental-benchmarks-and-validation-results) •
[Architecture](#system-architecture) •
[Hardware & Wiring](#hardware-setup-and-wiring) •
[UART Protocol](#binary-uart-wire-protocol) •
[Control & Physics](#control-law-mixing-matrix-and-simulation-physics) •
[Repo Structure](#repository-structure) •
[Quickstart](#quickstart) •
[Lessons Learned](#design-rationale-and-engineering-lessons) •
[Limitations & Roadmap](#scope-boundaries-limitations-and-roadmap) •
[Troubleshooting](#troubleshooting) •
[Citation](#research-context-citation-and-license)

</div>

> [!NOTE]
> **Manuscript & Project Scope:** This repository contains the complete firmware, ROS 2 workspace, Gazebo simulation world, and URDF model accompanying the paper *"A Low-Cost Hardware-in-the-Loop Architecture for ESP32-Based Quadrotor Firmware Evaluation Using ROS 2 and Gazebo."* The manuscript passed double-blind peer review and was **accepted at HRFEST 2026**, though it was **subsequently withdrawn by the author due to institutional reasons**. In alignment with the peer-reviewed paper, the primary contribution of this repository is the **formulation and experimental validation of the low-cost HITL execution and communication pipeline under real embedded constraints**, *not* a claim of an optimally tuned or flight-ready controller.

---

## Overview and Motivation

Physical multirotor unmanned aerial vehicles (UAVs) are inherently open-loop unstable and demand deterministic, high-rate closed-loop stabilization. While **Software-in-the-Loop (SIL)** simulation accelerates early algorithm prototyping, it runs entirely inside the host workstation's computational context—masking interrupt-driven peripheral behavior, Real-Time Operating System (RTOS) scheduling jitter, stack/mutex constraints, and physical serial bus bottlenecks that frequently destabilize flight code upon deployment.

At the same time, mainstream aerospace ecosystems such as **PX4** and **ArduPilot** rely on dedicated autopilot hardware that introduces significant financial cost and architectural complexity for lightweight academic testbeds, while standard microcontroller-to-ROS 2 bridges such as **micro-ROS** introduce dynamic memory allocations, complex DDS serialization layers, and transport buffers that consume scarce SRAM on low-cost silicon.

**The central question driving this project is straightforward:**
*Can a commodity microcontroller costing on the order of $5 USD (ESP32) execute a 100 Hz closed-loop attitude controller in real time—interfaced directly to ROS 2 and Gazebo—to reliably expose firmware, timing, and controller bugs before risking a physical airframe?*

### Core Engineering Highlights

- **Dual-Core FreeRTOS Determinism ([main.c](src/firmware/pid/main/main.c)):** Explicitly pins UART packet ingestion (`uart_rx_task`) to **Core 0** and the 100 Hz PID & actuator mixer (`pid_task`) to **Core 1** via native ESP-IDF `xTaskCreatePinnedToCore`, synchronized by a timeout-bounded mutex (`xMutex`, `5 ms`).
- **Physically Isolated Dual-UART Topology:** Keeps on-board USB (`UART0`) dedicated to ESP-IDF flashing and diagnostics while routing all binary HITL traffic over an external USB-to-TTL link on `UART2` (`GPIO 16/17`) at `115200 baud`.
- **Zero-Allocation Binary Wire Protocol ([huitzilin_serial.cpp](src/huitzilin_serial/src/huitzilin_serial.cpp)):** Bypasses DDS/micro-ROS overhead with packed fixed-size binary frames (`14 B` odometry, `18 B` teleop commands, `18 B` rotor setpoints), keeping static firmware DRAM down to **13,424 bytes (7.43%)**.
- **Analytically Grounded Physics ([huitzilin.urdf](src/huitzilin_description/urdf/huitzilin.urdf), [huitzilin.sdf](src/huitzilin_bringup/worlds/huitzilin.sdf)):** Tuned DART physics step size (`0.00025 s` / 4 kHz) and rotor inertia yield an empirical hover baseline (`681.35 rad/s`) within **0.1%** of the analytical static force-balance prediction (`681.7 rad/s`).
- **Two-Sided Fail-Safe Data Integrity:** Combines `std::memcpy` strict-aliasing-safe deserialization and plausibility bounds on the ROS 2 host with `isfinite`/`isnan`/`isinf` sanitization, `[0.0, 800.0] rad/s` clamping, and a `1.05 rad` (~60.2°) tilt-disarm cutoff on the ESP32.

---

## Experimental Benchmarks and Validation Results

All results below were measured end-to-end with the physical ESP32 running the committed firmware ([main.c](src/firmware/pid/main/main.c)) wired over `UART2` to a ROS 2 Jazzy + Gazebo Sim host.

| Metric | Measured Result | Target / Reference | Verification Method |
| :--- | :--- | :--- | :--- |
| **Gazebo → ROS 2 Odometry Rate** (`/huitzilin/odom`) | **99.7 Hz** ($\sigma \approx 0.2\text{–}0.3\text{ ms}$) | 100.0 Hz | `ros2 topic hz` (>3,000 samples) |
| **ESP32 → ROS 2 Rotor Rate** (`/huitzilin/motor_speed`) | **99.9 – 100.0 Hz** | 100.0 Hz | `ros2 topic hz` (>3,000 samples) |
| **Static Firmware DRAM** (`.data + .bss`) | **13,424 B** (7.43% of 180,736 B) | Low-footprint target | ESP-IDF build size (`idf.py size`) |
| **Flash Application Image** | **165,121 B** (15.75% of 1,048,576 B) | 2 MB Flash | ESP-IDF build size (`idf.py size`) |
| **Instruction RAM (IRAM)** | **48,163 B** (36.75% of 131,072 B) | 131,072 B | ESP-IDF build size (`idf.py size`) |
| **Hover Rotor Velocity Baseline** | **681.35 rad/s** (empirical) | **681.7 rad/s** (analytical) | `< 0.1%` discrepancy |
| **Roll Step Response** ($K_p=18, K_d=0.8, K_i=0$) | Directional actuation in **~1.2 s** | Closed-loop stability check | Growing half-cycles: `0.64 → 0.77 → 0.84 rad` |

### HITL Communication Reliability

External ROS 2 topic introspection (`ros2 topic hz`) across sustained runs exceeding 3,000 samples verified that:
- The Gazebo `OdometryPublisher` stream (`/huitzilin/odom`) maintained **99.7 Hz** with `0.2–0.3 ms` standard deviation.
- The ESP32-driven actuator command stream (`/huitzilin/motor_speed`)—published exactly once per firmware `pid_task` iteration—sustained **99.9–100.0 Hz** continuously without task watchdog resets or serial lockups.

### Firmware Memory Footprint

Compiled with ESP-IDF `v6.0.2` targeting `esp32` (`CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ=160`, `CONFIG_FREERTOS_HZ=100`, `2 MB` flash, debug optimization enabled in [sdkconfig](src/firmware/pid/sdkconfig)):

| Memory Region | Used (Bytes) | Available Total (Bytes) | Utilization (%) |
| :--- | ---: | ---: | ---: |
| **Flash (application image)** | 165,121 | 1,048,576 | 15.75% |
| **DRAM (static, `.data + .bss`)** | 13,424 | 180,736 | 7.43% |
| **IRAM (instruction)** | 48,163 | 131,072 | 36.75% |

> [!TIP]
> Leaving >92% of static DRAM headroom available easily accommodates the two `8192 B` FreeRTOS task stacks, `512 B` UART RX ring buffer, and future extensions such as a complementary/Kalman attitude filter or CRC framing without hitting memory exhaustion.

### Attitude Step-Response Evaluation

After climbing to a stable hover at $z = 5.13\text{ m}$ using provisional manual gains ($K_p = 18.0$, $K_d = 0.8$, $K_i = 0.0$), a single roll step command was injected via `huitzilin_teleop` at $t \approx 17.7\text{ s}$:

1. **End-to-End Pipeline Responsiveness:** Roll actuation initiated in the commanded direction within **~1.2 s** of command onset, confirming coherent signal propagation from keyboard input → `/cmd_vel` → UART2 → FreeRTOS PID → X-mixer → UART2 → Gazebo `MulticopterMotorModel`.
2. **Marginal Instability Exposed:** Rather than converging, the roll angle entered sustained oscillations with **growing peak-to-peak half-cycle amplitudes** (`0.64 rad`, `0.77 rad`, and `0.84 rad`), reaching a peak inclination of **`0.456 rad` (~26.1°)**—remaining safely below the firmware's `1.05 rad` (~60.2°) disarm boundary.
3. **Uncompensated Altitude Decay:** Because the active firmware regulates only inner-loop attitude (no outer altitude-hold loop), sustained roll tilt reduced the vertical thrust component ($T \cos\phi$), causing altitude to decay steadily from `5.13 m` to ground impact at $t \approx 24\text{ s}$.

> [!IMPORTANT]
> **Why this result matters:** This marginally unstable trajectory is **not** hidden—it is the experimental proof of the HITL testbed's value. Running unverified provisional gains on real dual-core ESP32 silicon against 4 kHz Gazebo dynamics safely exposed gain instability, cross-axis kinematic coupling, and the absence of outer-loop thrust compensation before a physical propeller ever spun.

---

## System Architecture

### End-to-End HITL Pipeline

```mermaid
flowchart LR
    subgraph GZ["Gazebo Sim (huitzilin.sdf — DART 4 kHz)"]
        MOTOR["MulticopterMotorModel x4 - velocity mode, slowdown 10"]
        DYN["Quadrotor Rigid Body - m = 1.62 kg"]
        ODOM["OdometryPublisher - 100 Hz"]
        JNT["JointStatePublisher"]
        MOTOR --> DYN
        DYN --> ODOM
        DYN --> JNT
    end

    subgraph ROS["ROS 2 Jazzy Host Workstation"]
        BR["ros_gz_bridge - gazebo_bridge.yaml"]
        TEL["huitzilin_teleop - /cmd_vel Twist"]
        SER["huitzilin_serial - /dev/ttyUSB0 rxThread"]
        RSP["robot_state_publisher and RViz2"]
        ODOM -->|"/model/huitzilin/odometry"| BR
        JNT -->|"/world/huitzilin_world/model/huitzilin/joint_state"| BR
        BR -->|"/huitzilin/odom"| SER
        BR -->|"/joint_states"| RSP
        TEL -->|"/cmd_vel"| SER
        SER -->|"/huitzilin/motor_speed"| BR
        BR -->|"/huitzilin/gazebo/command/motor_speed"| MOTOR
    end

    subgraph HW["Physical Serial Hardware"]
        TTL["External USB-to-TTL - 115200 8N1 No Flow Ctrl"]
        USB0["On-Board USB UART0 - idf.py flash and monitor"]
    end

    subgraph ESP["ESP32 Dual-Core FreeRTOS (ESP-IDF v6.0.2)"]
        RX["Core 0: uart_rx_task - Prio 10, 8192 B Stack, FSM"]
        MTX(["xMutex - 5 ms timeout"])
        PID["Core 1: pid_task - Prio 10, 8192 B Stack, 100 Hz"]
        MIX["X-Mixer + Fail-Safes - CLAMP 0..800, Tilt Disarm"]
        RX --> MTX
        MTX --> PID
        PID --> MIX
    end

    SER <-->|"0xAA 0xBB / 0xCC 0xDD / 0xEE 0xFF"| TTL
    TTL <-->|"UART2 - GPIO 16 RX / GPIO 17 TX"| RX
    MIX -->|"uart_write_bytes - UART2"| TTL
```

### Single 100 Hz Control-Loop Sequence

```mermaid
sequenceDiagram
    autonumber
    participant GZ as Gazebo Sim (DART)
    participant BR as ros_gz_bridge
    participant SER as huitzilin_serial (Host)
    participant RX as ESP32 Core 0 (uart_rx_task)
    participant PID as ESP32 Core 1 (pid_task)

    Note over GZ,BR: 100 Hz Odometry Stream
    GZ->>BR: gz.msgs.Odometry
    BR->>SER: /huitzilin/odom (nav_msgs/Odometry)
    SER->>SER: Quaternion to RPY (tf2::Matrix3x3)
    SER->>RX: UART2 TX [0xAA 0xBB | pitch, roll, yaw] (14 B)
    opt Pilot Keypress Active
        SER->>RX: UART2 TX [0xCC 0xDD | pitch, roll, yaw, throttle] (18 B)
    end
    RX->>RX: Byte-wise FSM parse
    RX->>PID: xSemaphoreTake(xMutex, 5 ms) -> update shared state

    Note over PID: Deterministic 10 ms Tick (vTaskDelay)
    PID->>PID: Tilt Check (|pitch| or |roll| > 1.05 rad -> Disarm 0)
    PID->>PID: Neutral Anti-Windup Reset + Discrete PID (Dt = 0.01 s)
    PID->>PID: X-Mixer + isfinite/isnan + CLAMP(0.0, 800.0)
    PID->>SER: UART2 TX [0xEE 0xFF | rotor_0..3] (18 B)
    SER->>SER: FSM parse + std::memcpy + bounds check (|w| <= 15000)
    SER->>BR: /huitzilin/motor_speed (actuator_msgs/Actuators)
    BR->>GZ: /huitzilin/gazebo/command/motor_speed
```

### Dual-Core FreeRTOS Task Allocation

Defined in [src/firmware/pid/main/main.c](src/firmware/pid/main/main.c):

| Task / Primitive | Core Affinity | Priority | Stack Size | Timing / Timeout | Responsibility |
| :--- | :--- | :---: | :---: | :--- | :--- |
| `uart_rx_task` | **Core 0** | `10` | `8192 B` | `10 ms` `uart_read_bytes` block; `5 ms` mutex timeout | Reads `UART_NUM_2` (`512 B` RX buffer), runs byte-wise FSM, updates `global_imu` & `global_keys`. |
| `pid_task` | **Core 1** | `10` | `8192 B` | `10 ms` (`100 Hz`, `CONFIG_FREERTOS_HZ=100`); `5 ms` mutex timeout | Reads shared state, runs tilt-disarm guard, computes discrete PID + X-mixer, transmits `0xEE 0xFF` packet. |
| `xMutex` | Shared | — | — | `pdMS_TO_TICKS(5)` | FreeRTOS mutex protecting `global_imu` and `global_keys` without deadlock risk. |
| `app_main` | Core 0 | `1` | Default | `1000 ms` idle loop | Configures `UART_NUM_2` (`115200 8N1`), creates `xMutex`, spawns pinned tasks. |

### ROS 2 ↔ Gazebo Topic Mapping

Configured in [src/huitzilin_bringup/config/gazebo_bridge.yaml](src/huitzilin_bringup/config/gazebo_bridge.yaml) and ROS 2 nodes:

| ROS 2 Topic | ROS 2 Message Type | Direction | Gazebo Topic / Consumer | Gazebo Message Type |
| :--- | :--- | :---: | :--- | :--- |
| `/clock` | `rosgraph_msgs/msg/Clock` | `GZ → ROS` | `/clock` | `gz.msgs.Clock` |
| `/joint_states` | `sensor_msgs/msg/JointState` | `GZ → ROS` | `/world/huitzilin_world/model/huitzilin/joint_state` | `gz.msgs.Model` |
| `/huitzilin/odom` | `nav_msgs/msg/Odometry` | `GZ → ROS` | `/model/huitzilin/odometry` | `gz.msgs.Odometry` |
| `/huitzilin/motor_speed` | `actuator_msgs/msg/Actuators` | `ROS → GZ` | `/huitzilin/gazebo/command/motor_speed` | `gz.msgs.Actuators` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `ROS → ROS` | `huitzilin_teleop` → `huitzilin_serial` | — |

---

## Hardware Setup and Wiring

### Bill of Materials

1. **ESP32 Development Board** (Xtensa dual-core LX6, tested at `160 MHz`, `2 MB` flash — e.g., ESP32-WROOM-32 DevKit)
2. **External 3.3 V USB-to-TTL UART Adapter** (e.g., CP2102, FT232RL, or CH340 configured for **3.3 V logic**)
3. **3× Female-to-Female Jumper Wires** (`TXD`, `RXD`, `GND`)
4. **Micro-USB / USB-C Cable** for on-board `UART0` (flashing & optional serial monitor)

### Why Dual-UART Separation Matters

The ESP32's default USB bridge is hardwired to **`UART0`**, which carries the ESP-IDF bootloader, firmware flashing traffic, and `ESP_LOG*` runtime diagnostics. Routing binary HITL packets over an external USB-to-TTL adapter wired to **`UART2` (`GPIO 16` / `GPIO 17`)** completely isolates high-rate binary control frames from console logs—preventing `ESP_LOG` ASCII text from corrupting the binary state machine and enabling simultaneous `idf.py monitor` debugging if needed.

### Pinout Wiring Table

| External USB-to-TTL Adapter | ESP32 Pin | Function | Notes |
| :--- | :--- | :--- | :--- |
| **`TXD`** | **`GPIO 16`** (`UART2 RX`) | Host → ESP32 | Carries `0xAA 0xBB` (odometry) & `0xCC 0xDD` (teleop) |
| **`RXD`** | **`GPIO 17`** (`UART2 TX`) | ESP32 → Host | Carries `0xEE 0xFF` (4× rotor setpoints) |
| **`GND`** | **`GND`** | Common Ground | Mandatory shared reference for signal integrity |

> [!WARNING]
> - **Use 3.3 V TTL logic levels only.** Connecting a 5 V UART adapter directly to `GPIO 16/17` can permanently damage the ESP32.
> - **Cross TX and RX:** Adapter `TXD` goes to ESP32 `GPIO 16` (`RX`), and adapter `RXD` goes to ESP32 `GPIO 17` (`TX`).

> [!TIP]
> [huitzilin_serial.cpp](src/huitzilin_serial/src/huitzilin_serial.cpp#L82) currently opens `/dev/ttyUSB0`. If your on-board USB (`UART0`) is also plugged into the host workstation, plug in the external `UART2` USB-to-TTL adapter **first** (so it enumerates as `/dev/ttyUSB0`), or unplug `UART0` after flashing before launching `huitzilin_serial`. Verify with `ls -l /dev/ttyUSB*`.

---

## Binary UART Wire Protocol

All HITL serial communication runs over `UART2` with zero dynamic heap allocation:

- **Serial Parameters:** `115200 baud`, `8 data bits`, `No parity`, `1 stop bit` (`8N1`)
- **Flow Control:** Hardware flow control disabled (`UART_HW_FLOWCTRL_DISABLE`); POSIX software flow control & canonical processing explicitly disabled (`~(IXON | IXOFF | IXANY | ...)`, `VMIN = 0`, `VTIME = 1`)
- **Encoding:** Tightly packed C/C++ structs (`__attribute__((packed))` / `#pragma pack(push, 1)`), little-endian IEEE-754 `float32`

### Packet Framing Specification

| Packet Name | Direction | Header Bytes | Payload Fields (`float32`) | Payload Size | Total Wire Size | Trigger / Rate |
| :--- | :--- | :---: | :--- | :---: | :---: | :--- |
| **Attitude Telemetry** (`ImuDataPacket`) | ROS 2 → ESP32 | `0xAA 0xBB` | `pitch`, `roll`, `yaw` (rad) | 12 B | **14 B** | On `/huitzilin/odom` callback (~100 Hz) |
| **Pilot Commands** (`KeysDataPacket`) | ROS 2 → ESP32 | `0xCC 0xDD` | `pitch`, `roll`, `yaw`, `throttle` | 16 B | **18 B** | On `/cmd_vel` callback (`huitzilin_teleop`) |
| **Rotor Setpoints** (`RpmDataPacket`) | ESP32 → ROS 2 | `0xEE 0xFF` | `rotor_0`, `rotor_1`, `rotor_2`, `rotor_3` (rad/s) | 16 B | **18 B** | Every `pid_task` tick (100 Hz) |

> [!NOTE]
> **Units Clarification (`RPM` vs. `rad/s`):** Several variable names in the source code (e.g., `RpmDataPacket`, `HOVER_BASELINE`, `MIN_RPM`, `MAX_RPM`) use the label `rpm`/`RPM` for historical convenience, but the actual physical values computed by the controller and consumed by Gazebo's `MulticopterMotorModel` (`<motorType>velocity</motorType>`) are rotor angular velocities in **`rad/s`** (`0.0` to `800.0 rad/s`).

**`geometry_msgs/Twist` → `KeysDataPacket` Channel Mapping ([huitzilin_serial.cpp](src/huitzilin_serial/src/huitzilin_serial.cpp#L184-L187)):**

| `Twist` Field | `KeysDataPacket` Field | Physical Meaning |
| :--- | :--- | :--- |
| `msg->linear.x` | `pitch` | Pitch setpoint (rad) |
| `-msg->angular.z` | `roll` | Roll setpoint (rad, negated to match frame convention) |
| `msg->linear.y` | `yaw` | Yaw setpoint (rad) |
| `msg->linear.z` | `throttle` | Open-loop velocity offset around `681.35 rad/s` |

<details>
<summary><strong>Packed Struct Definitions &amp; Byte-Wise Finite-State Machines (FSM)</strong></summary>

**Host Side (`src/huitzilin_serial/src/huitzilin_serial.cpp`):**
```cpp
#pragma pack(push, 1)
struct ImuDataPacket  { uint8_t header1; uint8_t header2; float pitch; float roll; float yaw; };
struct KeysDataPacket { uint8_t header1; uint8_t header2; float pitch; float roll; float yaw; float throttle; };
struct RpmPayload     { float rotor_0; float rotor_1; float rotor_2; float rotor_3; };
#pragma pack(pop)
```

**Host RX State Machine (`rxThread`):**
1. `WAIT_FOR_EE` — advances to `WAIT_FOR_FF` on `0xEE`.
2. `WAIT_FOR_FF` — resets `payload_index = 0` and advances to `READ_RPM_PAYLOAD` on `0xFF` (stays in `WAIT_FOR_FF` on consecutive `0xEE`, otherwise returns to `WAIT_FOR_EE`).
3. `READ_RPM_PAYLOAD` — collects 16 bytes, copies safely via `std::memcpy(&rpm_data, payload, sizeof(RpmPayload))`, validates non-NaN and `|ω| <= 15000.0f`, and publishes `actuator_msgs::msg::Actuators` on `/huitzilin/motor_speed`.

**Firmware RX State Machine (`uart_rx_task` in `src/firmware/pid/main/main.c`):**
1. `WAIT_FOR_HEADER1` — `0xAA` → `WAIT_FOR_BB`; `0xCC` → `WAIT_FOR_DD`.
2. `WAIT_FOR_BB` — `0xBB` → `READ_IMU_PAYLOAD` (`12 B`); handles re-sync on `0xAA`/`0xCC`.
3. `WAIT_FOR_DD` — `0xDD` → `READ_KEYS_PAYLOAD` (`16 B`); handles re-sync on `0xAA`/`0xCC`.
4. `READ_IMU_PAYLOAD` / `READ_KEYS_PAYLOAD` — acquires `xMutex` (`5 ms` timeout), copies fields to `global_imu` / `global_keys`, and returns to `WAIT_FOR_HEADER1`.

</details>

### Two-Sided Data-Integrity & Fail-Safe Layers

| Layer | Location | Protection Implemented |
| :--- | :--- | :--- |
| **1. Strict-Aliasing-Safe Deserialization** | [huitzilin_serial.cpp](src/huitzilin_serial/src/huitzilin_serial.cpp#L238-L239) | Copies raw RX bytes into `RpmPayload` with `std::memcpy` instead of casting `uint8_t*` to struct pointer. |
| **2. Plausibility Filter (Host)** | [huitzilin_serial.cpp](src/huitzilin_serial/src/huitzilin_serial.cpp#L242-L250) | Discards any packet where any rotor is `NaN` or `|rotor_i| > 15000.0f` (mitigating header-byte collision inside float payloads). |
| **3. Control Output Sanitization (ESP32)** | [main.c](src/firmware/pid/main/main.c#L261-L263) | Replaces any non-finite PID output (`!isfinite`) with `0.0f` before mixing. |
| **4. Post-Mixer NaN/Inf Guard & Saturation** | [main.c](src/firmware/pid/main/main.c#L280-L289) | Substitutes `0.0f` on `isnan`/`isinf` per rotor and applies `CLAMP(rotor_i, 0.0f, 800.0f)`. |
| **5. Critical Tilt Disarm Guard** | [main.c](src/firmware/pid/main/main.c#L206-L222) | Instantly transmits `0.0f` to all four rotors whenever `|pitch| > 1.05 rad` or `|roll| > 1.05 rad` (~60.2°). |

---

## Control Law, Mixing Matrix, and Simulation Physics

### Inner-Loop Attitude PID Controller

Implemented in `pid_task` ([main.c](src/firmware/pid/main/main.c#L177-L311)) at $\Delta t = 0.01\text{ s}$ ($100\text{ Hz}$). For each rotational channel $k \in \{\text{pitch}, \text{roll}, \text{yaw}\}$:

$$e_k(t) = r_k(t) - y_k(t)$$

$$u_k(t) = K_p e_k(t) + K_i \sum e_k(t)\,\Delta t - K_d \frac{y_k(t) - y_k(t - \Delta t)}{\Delta t}$$

Key implementation properties:
- **Derivative-on-Measurement:** The derivative term differentiates measured attitude $-K_d \frac{y_k(t) - y_k(t - \Delta t)}{\Delta t}$ rather than $e_k(t)$, eliminating **setpoint derivative kick** when discrete keyboard steps are applied.
- **Explicit Neutral Anti-Windup Reset:** Whenever $r_{\text{pitch}} = r_{\text{roll}} = r_{\text{yaw}} = 0$, all three integral accumulators (`integral_pitch`, `integral_roll`, `integral_yaw`) are zeroed to prevent stale windup after returning to neutral.
- **Yaw Command Behavior:** `huitzilin_teleop` emits `±0.3 rad/s` on `linear.y` while `j`/`l` is held (and `0.0` otherwise); `pid_task` evaluates $e_{\text{yaw}} = r_{\text{yaw}} - y_{\text{yaw}}$ directly as an attitude error setpoint.

| Parameter | Symbol / Macro | Value in Firmware | Purpose |
| :--- | :--- | :--- | :--- |
| Proportional Gain | `KP` | `18.0f` | Provisional inner-loop attitude stiffness |
| Integral Gain | `KI` | `0.0f` | Intentionally disabled (no persistent steady-state offset observed) |
| Derivative Gain | `KD` | `0.8f` | Provisional rate damping |
| Control Period | `DT` | `0.01f` s (`100 Hz`) | Fixed discrete step matching `vTaskDelay(pdMS_TO_TICKS(10))` |
| Hover Baseline | `HOVER_BASELINE` | `681.35f` rad/s | Empirical equilibrium rotor velocity |
| Actuator Limits | `MIN_RPM` / `MAX_RPM` | `0.0f` / `800.0f` rad/s | Hard physical saturation clamp (`CLAMP`) |
| Tilt Disarm Threshold | `MAX_TILT_RAD` | `1.05f` rad (~60.2°) | Instant all-rotor zero-command safety cutoff |

### X-Configuration Rotor Allocation & Mixing Matrix

With $\Omega_{\text{base}} = \Omega_{\text{hover}} + u_{\text{throttle}}$ (`681.35 + local_keys.throttle`), the four rotor angular velocity setpoints are allocated and clamped via:

$$\begin{bmatrix} \Omega_0 \\ \Omega_1 \\ \Omega_2 \\ \Omega_3 \end{bmatrix} = \begin{bmatrix} 1 & -1 & -1 & 1 \\ 1 & 1 & 1 & 1 \\ 1 & -1 & 1 & -1 \\ 1 & 1 & -1 & -1 \end{bmatrix} \begin{bmatrix} \Omega_{\text{base}} \\ u_{\text{pitch}} \\ u_{\text{roll}} \\ u_{\text{yaw}} \end{bmatrix}, \qquad \Omega_i = \operatorname{clamp}(\Omega_i, 0.0, 800.0)$$

Verified against [huitzilin.urdf](src/huitzilin_description/urdf/huitzilin.urdf):

| Rotor | URDF Link / Joint | Position `(x, y, z)` m | Spin Direction | Mixing Equation |
| :---: | :--- | :---: | :---: | :--- |
| **0** | `rotor0_link` / `base_rotor0_joint` | `(0.13, -0.22, 0.023)` | `ccw` | $\Omega_{\text{base}} - u_{\text{pitch}} - u_{\text{roll}} + u_{\text{yaw}}$ |
| **1** | `rotor1_link` / `base_rotor1_joint` | `(-0.13, 0.20, 0.023)` | `ccw` | $\Omega_{\text{base}} + u_{\text{pitch}} + u_{\text{roll}} + u_{\text{yaw}}$ |
| **2** | `rotor2_link` / `base_rotor2_joint` | `(0.13, 0.22, 0.023)` | `cw` | $\Omega_{\text{base}} - u_{\text{pitch}} + u_{\text{roll}} - u_{\text{yaw}}$ |
| **3** | `rotor3_link` / `base_rotor3_joint` | `(-0.13, -0.20, 0.023)` | `cw` | $\Omega_{\text{base}} + u_{\text{pitch}} - u_{\text{roll}} - u_{\text{yaw}}$ |

### Analytical Hover Equilibrium

From static vertical force balance across four identical rotors with total vehicle mass $m = 1.5\text{ kg} + 4 \times 0.03\text{ kg} = 1.62\text{ kg}$, gravitational acceleration $g = 9.81\text{ m/s}^2$, and motor thrust coefficient $k_t = 8.54858 \times 10^{-6}\text{ N}\cdot\text{s}^2/\text{rad}^2$:

$$\Omega_{\text{hover}} = \sqrt{\frac{mg}{4k_t}} = \sqrt{\frac{1.62 \times 9.81}{4 \times 8.54858 \times 10^{-6}}} \approx 681.7\text{ rad/s}$$

This matches the empirically tuned firmware constant `HOVER_BASELINE = 681.35f` within **< 0.1%**.

<details>
<summary><strong>Gazebo Sim World (DART) &amp; MulticopterMotorModel Physics Parameters</strong></summary>

Defined in [src/huitzilin_bringup/worlds/huitzilin.sdf](src/huitzilin_bringup/worlds/huitzilin.sdf) and [src/huitzilin_description/urdf/huitzilin.urdf](src/huitzilin_description/urdf/huitzilin.urdf):

| Component | Parameter | Value | Purpose |
| :--- | :--- | :--- | :--- |
| **World Physics (`huitzilin.sdf`)** | `type` | `dart` | DART rigid-body solver |
| | `max_step_size` | `0.00025` s (4 kHz) | Prevents high-RPM propeller integration instability |
| | `real_time_factor` | `1.0` | Real-time lock for physical ESP32 synchronization |
| **Airframe (`base_link`)** | `mass` | `1.5` kg | Main X3 body mass (`box 0.47 x 0.47 x 0.11 m`) |
| | `inertia` | `ixx=0.0347563, iyy=0.07, izz=0.0977` | Diagonal inertia tensor ($\text{kg}\cdot\text{m}^2$) |
| **Rotors (`rotor0..3_link`)** | `mass` | `0.03` kg (each) | Increased from tiny X3 defaults for solver stability |
| | `inertia` | `ixx=1e-5, iyy=4.17041e-5, izz=4.26041e-5` | Tuned rotor rotational inertia |
| **Motor Plugin (`MulticopterMotorModel`)** | `motorConstant` ($k_t$) | `8.54858e-06` | Thrust constant ($\text{N}\cdot\text{s}^2/\text{rad}^2$) |
| | `momentConstant` | `0.016` | Torque-to-thrust yaw reaction ratio |
| | `maxRotVelocity` | `800.0` rad/s | Upper rotor angular velocity bound |
| | `rotorVelocitySlowdownSim` | `10` | Visual/physical spin scaling factor for numerical stability |
| | `timeConstantUp` / `Down` | `0.0125` / `0.025` s | First-order motor spin-up / spin-down lag |
| | `rotorDragCoefficient` | `8.06428e-05` | Blade aerodynamic drag coefficient |
| | `rollingMomentCoefficient` | `1e-06` | Rotor rolling moment coefficient |
| **Sensors / Publishers** | `OdometryPublisher` | `100` Hz | Publishes ground-truth vehicle pose/orientation |
| | `imu_sensor` | `100` Hz | Updated from 1 Hz default to match control rate |

</details>

---

## Repository Structure

```text
huitzilin-hitl-esp32/
├── LICENSE                                                  # Apache License 2.0
├── README.md                                                # Project & research documentation
└── src/
    ├── firmware/
    │   ├── COLCON_IGNORE                                    # Keeps colcon from indexing ESP-IDF CMake
    │   └── pid/                                             # Bare-metal ESP-IDF v6.0.2 FreeRTOS project
    │       ├── CMakeLists.txt
    │       ├── sdkconfig                                    # esp32, 160 MHz, 2 MB flash, 100 Hz tick
    │       └── main/
    │           ├── CMakeLists.txt
    │           └── main.c                                   # Dual-core uart_rx_task + pid_task + X-mixer
    ├── huitzilin_bringup/                                   # Gazebo world, ros_gz_bridge, and launch files
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── config/gazebo_bridge.yaml                        # ROS 2 <-> Gazebo topic & message mappings
    │   ├── launch/huitzilin_gazebo.launch.xml               # RSP + Gazebo + create + bridge + RViz2
    │   └── worlds/huitzilin.sdf                             # huitzilin_world (DART 4 kHz, ground plane)
    ├── huitzilin_description/                               # Quadrotor URDF, meshes, and RViz layout
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── meshes/                                          # x3.dae, x3.jpg, propeller_cw/ccw.dae
    │   ├── rviz/urdf_config.rviz
    │   └── urdf/huitzilin.urdf                              # X3 frame + 4x MulticopterMotorModel + Odom/IMU
    ├── huitzilin_serial/                                    # C++20/rclcpp UART2 <-> ROS 2 bridge node
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   └── src/huitzilin_serial.cpp                         # termios 115200 8N1 TX + detached RX FSM thread
    └── huitzilin_teleop/                                    # Python/rclpy non-blocking keyboard teleop
        ├── package.xml
        ├── setup.py
        └── huitzilin_teleop/huitzilin_teleop.py             # termios raw key reader -> /cmd_vel Twist
```

| Package / Directory | Language / Framework | Responsibility |
| :--- | :--- | :--- |
| [`src/firmware/pid`](src/firmware/pid/main/main.c) | C / ESP-IDF + FreeRTOS | Target flight firmware: UART2 FSM parser (Core 0) + 100 Hz attitude PID & X-mixer (Core 1). |
| [`src/huitzilin_serial`](src/huitzilin_serial/src/huitzilin_serial.cpp) | C++ / `rclcpp` + POSIX `termios` | Host serial bridge: converts `/huitzilin/odom` quaternions to RPY, forwards `/cmd_vel`, publishes `/huitzilin/motor_speed`. |
| [`src/huitzilin_teleop`](src/huitzilin_teleop/huitzilin_teleop/huitzilin_teleop.py) | Python / `rclpy` + `termios` | Raw terminal pilot interface publishing `geometry_msgs/msg/Twist` attitude & throttle offsets. |
| [`src/huitzilin_bringup`](src/huitzilin_bringup/launch/huitzilin_gazebo.launch.xml) | XML / YAML / SDF | Launches `robot_state_publisher`, Gazebo Sim (`huitzilin.sdf`), `ros_gz_bridge`, and `rviz2`. |
| [`src/huitzilin_description`](src/huitzilin_description/urdf/huitzilin.urdf) | URDF / COLLADA | Quadrotor kinematic/inertial model, Gazebo `MulticopterMotorModel` plugins, and RViz config. |

---

## Quickstart

### Prerequisites

- **Operating System:** Ubuntu 24.04 LTS (Noble Numbat)
- **ROS 2 Distribution:** **ROS 2 Jazzy Jalisco**
- **Embedded SDK:** **ESP-IDF** (tested with `v6.0.2`, target `esp32`)
- **ROS 2 & Gazebo Packages:**

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-rviz2 \
  ros-jazzy-actuator-msgs \
  ros-jazzy-tf2-geometry-msgs
```

- **Serial Port Permissions:** Grant your user access to `/dev/ttyUSB*` (log out and back in after running):

```bash
sudo usermod -aG dialout "$USER"
```

### 1. Clone the Repository

```bash
git clone https://github.com/gomezluis2907/huitzilin-hitl-esp32.git
cd huitzilin-hitl-esp32
```

### 2. Build & Flash the ESP32 Firmware (via `UART0`)

Connect the ESP32's on-board USB port (`UART0`), load your ESP-IDF environment, inspect the memory footprint, and flash:

```bash
cd src/firmware/pid
. "$HOME/esp/esp-idf/export.sh"

idf.py set-target esp32
idf.py build
idf.py size
idf.py -p /dev/ttyUSB0 flash
```

*(Optional)* Open the `UART0` debug monitor to verify boot messages, then exit with `Ctrl+]`:

```bash
idf.py -p /dev/ttyUSB0 monitor
```

### 3. Build the ROS 2 Workspace

Return to the repository root. Note that [`src/firmware/COLCON_IGNORE`](src/firmware/COLCON_IGNORE) automatically prevents `colcon` from attempting to build the ESP-IDF firmware directory.

```bash
cd ../../..
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 4. Wire `UART2` and Launch the HITL Loop

1. Connect the external 3.3 V USB-to-TTL adapter to ESP32 **`GPIO 16` (`RX`)**, **`GPIO 17` (`TX`)**, and **`GND`** (see [Hardware Setup and Wiring](#hardware-setup-and-wiring)).
2. Ensure the external USB-to-TTL adapter is enumerated at **`/dev/ttyUSB0`** (`ls -l /dev/ttyUSB*`).
3. Open **three terminals**, sourcing `install/setup.bash` in each, and start the pipeline in order:

**Terminal 1 — Gazebo Sim, `ros_gz_bridge`, `robot_state_publisher`, and RViz2:**
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch huitzilin_bringup huitzilin_gazebo.launch.xml
```

**Terminal 2 — ESP32 UART2 Serial Bridge:**
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run huitzilin_serial huitzilin_serial
```
*Expected output:* `Huitzilin Serial has been started` and `/dev/ttyUSB0 port opened at 115200 baud.`

**Terminal 3 — Keyboard Teleoperation Node:**
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run huitzilin_teleop huitzilin_teleop
```

### 5. Verify Closed-Loop Health

In a fourth terminal, confirm that the physical UART2 link sustains the `100 Hz` closed loop:

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic hz /huitzilin/odom          # Expected: ~99.7 Hz
ros2 topic hz /huitzilin/motor_speed   # Expected: ~99.9 - 100.0 Hz
ros2 topic echo /huitzilin/motor_speed --once
```
When the quadrotor is level on the ground or hovering without roll/pitch/yaw commands, all four `velocity` entries in `/huitzilin/motor_speed` should read near **`681.35` rad/s** (or `0.0` if tilted beyond `1.05 rad`).

### Teleoperation Keybindings

Defined in [src/huitzilin_teleop/huitzilin_teleop/huitzilin_teleop.py](src/huitzilin_teleop/huitzilin_teleop/huitzilin_teleop.py):

| Key | Action | `Twist` Field | Command Magnitude |
| :---: | :--- | :--- | :--- |
| **`w` / `s`** | Pitch Forward / Backward | `linear.x` | `±0.15 rad` (~8.6°) |
| **`a` / `d`** | Roll Left / Right | `angular.z` | `±0.15 rad` (~8.6°) |
| **`j` / `l`** | Yaw Left / Right | `linear.y` | `±0.3 rad/s` (published while held; processed as yaw setpoint) |
| **`i` / `k`** | Ascend / Descend | `linear.z` | `±50.0 rad/s` offset around `HOVER_BASELINE` (`681.35 rad/s`) |
| **`SPACE`** | Reset All Setpoints | All zero | `0.0` (also triggers firmware integral accumulator reset) |
| **`Ctrl+C`** | Quit & Zero | All zero | Restores terminal `termios` state and sends stop `Twist` |

---

## Design Rationale and Engineering Lessons

### Architectural Trade-offs

| Decision | Chosen Approach | Alternative Considered | Rationale |
| :--- | :--- | :--- | :--- |
| **Transport Layer** | Custom packed binary UART (`115200 8N1`) | **micro-ROS** (XRCE-DDS) | Embedded DDS introduces dynamic memory allocation, serialization layers, and transport buffers; the custom protocol holds static DRAM to **13.4 kB (7.43%)** with deterministic framing. |
| **Firmware SDK** | Native **ESP-IDF v6.0.2** + FreeRTOS | **Arduino** core for ESP32 | Arduino abstracts away low-level RTOS control; native ESP-IDF exposes `xTaskCreatePinnedToCore` for strict Core 0 / Core 1 separation and direct `uart_driver_install` configuration. |
| **Teleoperation** | Custom `huitzilin_teleop` (`termios`) | `teleop_twist_keyboard` | Standard `teleop_twist_keyboard` lacks native throttle/ascend-descend step offsets around an equilibrium rotor baseline and requires buffered input patterns ill-suited for step-response testing. |

### Real Bugs Exposed & Fixed During HITL Development

Building and running the physical HITL loop surfaced several subtle hardware, compiler, and simulation bugs that pure SIL or static inspection would easily miss:

1. **C++ Strict-Aliasing Undefined Behavior (`huitzilin_serial.cpp`):** Reinterpreting a `uint8_t[]` RX buffer as a packed struct pointer violated C++ strict-aliasing rules, yielding corrupted floats under compiler optimization and crashing Gazebo. Replaced with `std::memcpy(&rpm_data, payload, sizeof(RpmPayload))`.
2. **Linux TTY Software Flow Control Corrupting Binary Streams (`huitzilin_serial.cpp`):** Default `termios` `IXON`/`IXOFF` flags intercepted raw IEEE-754 bytes matching `0x11` (XON) and `0x13` (XOFF) inside floating-point payloads. Explicitly clearing `IXON | IXOFF | IXANY` and disabling `OPOST`/`ICANON` established a clean 8-bit binary pipe.
3. **Header-Byte Collision in Raw Float Payloads (`huitzilin_serial.cpp` & `main.c`):** Because the protocol uses fixed headers without a CRC, float bit patterns matching `0xEE 0xFF` could misalign the parser. Adding two-sided guards (`isnan` + `|ω| <= 15000.0f` on the host; `!isfinite`, `isnan`/`isinf`, and `CLAMP(0.0, 800.0)` on the ESP32) prevented corrupted packets from destabilizing the physics engine.
4. **High-RPM Gazebo Physics Divergence (`huitzilin.sdf` & `huitzilin.urdf`):** Default time steps and tiny X3 rotor link masses caused the DART solver to blow up under rapid rotor velocity steps. Setting `max_step_size = 0.00025 s` (4 kHz), `rotorVelocitySlowdownSim = 10`, and rotor mass `0.03 kg` stabilized rotor dynamics.
5. **Setpoint Derivative Kick (`main.c`):** Computing the derivative term on error $e_k(t)$ injected huge spikes on discrete keyboard steps. Switching to **derivative-on-measurement** (`-KD * (meas - prev_meas) / DT`) eliminated step-input spikes.
6. **Persistent Integral Windup After Reset (`main.c`):** Pressing `SPACE` left residual integral error active. Adding an explicit zero-setpoint reset cleared all three integral accumulators whenever `pitch == 0 && roll == 0 && yaw == 0`.
7. **Topic Name & Sensor Rate Mismatches (`gazebo_bridge.yaml` & `huitzilin.urdf`):** Fixed an outdated world name in `/joint_states` (`huitzilin_world`) that starved RViz2, and raised the simulated IMU rate from `1 Hz` to `100 Hz` to align with the firmware loop.
8. **FreeRTOS Task Stack Overflow (`main.c`):** Expanded `uart_rx_task` and `pid_task` stack allocations from `4096 B` to `8192 B` to accommodate nested UART/math call frames safely.

---

## Scope Boundaries, Limitations, and Roadmap

In keeping with Section VI of the HRFEST 2026 manuscript, the following **deliberate scope boundaries** isolate pipeline validation from downstream flight-control features:

- **Ground-Truth Odometry (No Sensor Noise/Estimation):** `huitzilin_serial` feeds ground-truth Euler angles from `/huitzilin/odom` rather than a noisy simulated IMU + EKF/complementary filter, isolating HITL transport and control behavior from state-estimation errors.
- **Inner Attitude Loop Only:** No outer position or altitude-hold loop is implemented. `i`/`k` throttle inputs are open-loop offsets to `681.35 rad/s`, which explains the uncompensated altitude decay during sustained roll.
- **Provisional Shared PID Gains:** A single manual gain tuple ($K_p = 18.0, K_d = 0.8, K_i = 0.0$) is applied across pitch, roll, and yaw, yielding a functional yet **marginally unstable** response without formal per-axis stability margin analysis.
- **Header-Only Framing Without CRC:** Bounds checks mitigate corrupted packets, but a desynchronized payload that decodes within `[0, 15000]` can evade detection until CRC/COBS framing is added. *(Note also that `uart_rx_task` on the ESP32 still casts `payload` via `ImuPayload*` / `KeysPayload*`, whereas the host node already uses `std::memcpy`.)*
- **Aggregate Rate vs. On-Chip WCET Profiling:** `ros2 topic hz` confirms `99.9–100.0 Hz` mean end-to-end throughput, not microsecond-level worst-case execution time (WCET) or FreeRTOS task-switching jitter on the ESP32.
- **Hardcoded Host Serial Device:** `huitzilin_serial.cpp` opens `/dev/ttyUSB0` directly rather than reading a ROS 2 parameter.

### Roadmap

- [ ] **Sensor Realism & State Estimation:** Switch feedback to the 100 Hz simulated `/imu` sensor with realistic Gaussian noise/bias and implement a Mahony complementary filter or EKF on the ESP32.
- [ ] **Cascaded Outer-Loop Control:** Add an altitude-hold ($z$) and horizontal position/velocity outer loop driving inner attitude setpoints.
- [ ] **Formal Per-Axis Tuning & Stability Analysis:** Replace provisional shared gains with independent pitch, roll, and yaw PID tuning and gain/phase margin verification.
- [ ] **Deterministic Packet Integrity:** Add **CRC-16 + COBS** framing to the binary UART protocol and replace the remaining pointer casts in `main.c` (`uart_rx_task`) with `std::memcpy`/`memcpy`.
- [ ] **On-Chip Real-Time Profiling:** Instrument `pid_task` and `uart_rx_task` with ESP32 hardware timers / `esp_timer_get_time()` and FreeRTOS runtime stats to measure WCET and task jitter.
- [ ] **Ergonomic Host Bridge:** Expose `serial_port` and `baud_rate` as ROS 2 node parameters in `huitzilin_serial` and add automated `rosbag2` step-response plotting scripts.

---

## Troubleshooting

<details>
<summary><strong>Click to expand common setup &amp; runtime fixes</strong></summary>

| Symptom | Likely Cause | Fix |
| :--- | :--- | :--- |
| `Failed to open /dev/ttyUSB0.` | Missing `dialout` permissions, unplugged adapter, or adapter enumerated as `/dev/ttyUSB1`. | Run `sudo usermod -aG dialout "$USER"` (and re-login). Run `ls -l /dev/ttyUSB*`; unplug `UART0` or plug `UART2` USB-to-TTL in first so it takes `/dev/ttyUSB0`. |
| Motors immediately drop to `0.0` in `/huitzilin/motor_speed` | Vehicle pitch or roll exceeded `MAX_TILT_RAD = 1.05 rad` (~60.2°), triggering the firmware tilt-disarm guard. | Reset the Gazebo simulation world (`huitzilin_gazebo.launch.xml`) and keep initial roll/pitch steps moderate. |
| `colcon build` fails inside `src/firmware` | `COLCON_IGNORE` missing or deleted. | Ensure empty file [`src/firmware/COLCON_IGNORE`](src/firmware/COLCON_IGNORE) exists; build firmware exclusively with `idf.py` inside `src/firmware/pid`. |
| Low Gazebo Real-Time Factor (`RTF < 1.0`) | `huitzilin.sdf` runs DART at `4 kHz` (`max_step_size = 0.00025 s`), which is CPU-intensive on older machines. | Close background GPU/CPU loads or run Gazebo headless (`gz_args:="-r -s ..."`) if visualization is only needed in RViz2. |
| Corrupted packets or missed 100 Hz timing on ESP32 | Debug `ESP_LOGI` lines inside `uart_rx_task` were uncommented, saturating serial/CPU time. | Keep high-frequency `ESP_LOGI` lines inside `uart_rx_task` commented out (see [`main.c`](src/firmware/pid/main/main.c#L134)). |

</details>

---

## Research Context, Citation, and License

### Manuscript History

This codebase was developed as the open-source implementation for the research paper:

> **A Low-Cost Hardware-in-the-Loop Architecture for ESP32-Based Quadrotor Firmware Evaluation Using ROS 2 and Gazebo**
> *Luis Gomez (Huitzilin Aerospace)*

The manuscript underwent double-blind peer review and was **accepted for HRFEST 2026**, after which it was **withdrawn by the author due to institutional reasons**. All firmware source code, simulation parameters, protocol specifications, and reproducible workspace configurations remain publicly available here so researchers and robotics engineers can build upon or benchmark against the validated HITL architecture.

### Citation

If you use this architecture, binary UART bridge, or Gazebo/URDF configuration in academic work or student robotics projects, please cite this repository:

```bibtex
@software{gomez2026huitzilin_hitl,
  author       = {Gomez, Luis},
  title        = {Huitzilin Aerospace: A Low-Cost Hardware-in-the-Loop Architecture for ESP32-Based Quadrotor Firmware Evaluation Using ROS 2 and Gazebo},
  year         = {2026},
  url          = {https://github.com/gomezluis2907/huitzilin-hitl-esp32},
  note         = {Accompanying implementation for manuscript accepted at HRFEST 2026 (subsequently withdrawn due to institutional reasons)}
}
```

### License

Distributed under the **Apache License, Version 2.0**. See [`LICENSE`](LICENSE) for the full license text. *(Note: individual ROS 2 package manifests under `src/` also carry `MIT` metadata tags from initial package scaffolding.)*
