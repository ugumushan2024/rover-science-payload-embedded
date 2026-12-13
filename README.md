<div align="center">

# Rover Science Payload — Embedded Control System

**Distributed 3-Node ESP32 Architecture & Hardware Design for GTU Rover Team**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![MCU](https://img.shields.io/badge/MCU-ESP32--WROOM--32-red.svg)]()
[![Host](https://img.shields.io/badge/Host-Jetson%20Orin%20%7C%20ROS%202-76B900.svg)]()
[![EDA](https://img.shields.io/badge/Hardware-KiCad%209-314CB0.svg)]()

<br>

<img src="docs/images/hero_electronics_bay.jpg" alt="GTU Rover Electronics Bay — 3x ESP32, Jetson Orin, Power Distribution" width="800"/>

*Integrated electronics bay: 3-node ESP32 control board (left), NVIDIA Jetson Orin host (center), and isolated DC-DC power distribution stage (right).*

</div>

<br>

## Overview

This repository contains the embedded firmware and KiCad electrical schematics for the **GTU Rover Team Science Payload**, deployed at the **European Rover Challenge (ERC)**.

To isolate noisy high-current actuators from sensitive analytical sensors, the system is split across **three ESP32 nodes** communicating over deterministic binary UART links with an **NVIDIA Jetson Orin (ROS 2)** host computer.

---

## System Architecture

```text
                   ┌───────────────────────────────┐
                   │   NVIDIA Jetson Orin (ROS 2)  │
                   └──────────────┬────────────────┘
                                  │ USB / UART0 (115200 baud)
                                  │ Binary Packets (0xAA + XOR Checksum)
                   ┌──────────────▼────────────────┐
                   │       Master Node (ESP32)     │
                   │  • Telemetry Bridge (2 Hz)    │
                   │  • 3x DC Motor PWM Control    │
                   │  • 3x Relay Status Tower LEDs │
                   └───────┬───────────────┬───────┘
          UART2 (115200)   │               │   UART (115200)
                           │               │
      ┌────────────────────▼─────┐   ┌─────▼────────────────────┐
      │   Sensor Slave (ESP32)   │   │    Motor Slave (ESP32)   │
      │  • MQ-4 / MQ-7 Gas       │   │  • 3x BTS7960 DC Drivers │
      │  • 2x Soil Moisture      │   │  • 2x TMC2209 Steppers   │
      │  • 2x HX711 Load Cells   │   │  • StallGuard4 Homing    │
      │  • ADS1115 (pH Probe)    │   │  • Non-Blocking Stepping │
      │  • BMP280 & SCD30 (I2C)  │   └──────────────────────────┘
      └──────────────────────────┘
```

---

## Hardware Showcase

| Field Deployment (ERC) | Dual-Tier ESP32 & TMC2209 Stack | Benchtop Integration & Power Bus |
| :---: | :---: | :---: |
| <img src="docs/images/rover_erc_field.jpg" width="260"/> | <img src="docs/images/esp32_tmc2209_stack.jpg" width="260"/> | <img src="docs/images/erc_bench_integration.jpg" width="260"/> |
| *GTU Rover operating on the Mars yard with active relay-driven status tower.* | *Custom 3D-printed 2-tier stack housing ESP32 nodes and TMC2209 drivers.* | *Field wiring of relay modules, motor drivers, and terminal distribution board.* |

---

## Key Engineering Highlights

* **Deterministic Binary Protocol:** Uses packed C structs (`__attribute__((packed))`) framed with a `0xAA` sync byte and verified via an 8-bit XOR checksum at 115200 baud.
* **Non-Blocking Stepper & StallGuard4:** Custom `micros()`-based stepping drives dual NEMA 17 motors without blocking UART parsing. TMC2209 `SG_RESULT()` is polled over UART2 every 50 ms for sensorless lid-closure detection.
* **Noise Immunity & Protection (KiCad 9):**
  * **Star Grounding:** Separate clean logic ground (`temiz_GND`) and dirty power ground (`kirli_GND`) joined at a single low-impedance point at the battery.
  * **Fault Protection:** `1N4007` flyback diodes on status-tower relays, `10 kΩ` pull-downs on BTS7960 PWM lines to prevent boot-time spin, `220 Ω` signal damping resistors, and bulk electrolytic/ceramic decoupling on motor rails.
  * **3.3 V Logic Safety:** HX711 amplifiers powered strictly from `3.3 V` to protect ESP32 GPIOs.

---

## Technical Reference

<details>
<summary><b>1. Binary Communication Packets (SensorData_t & MotorCommand_t)</b></summary>
<br>

**Telemetry Packet — `SensorData_t` (33 bytes)**
| Field | Type | Description / Unit |
| :--- | :--- | :--- |
| `mq4_val` / `mq7_val` | `uint16_t` | Methane (CH₄) & Carbon Monoxide (CO) (ppm) |
| `nem_1_val` / `nem_2_val` | `uint16_t` | Soil moisture channels 1 & 2 (0–100% RH) |
| `ph_val` | `float` | Sample pH reading via 16-bit ADS1115 |
| `raw_weight_1` / `2` | `int32_t` | Sample mass from dual HX711 load cells (g) |
| `co2` | `float` | CO₂ concentration from SCD30 (ppm) |
| `temperature` / `pressure` | `float` | Ambient temp (°C) & pressure (Pa) via BMP280 |
| `checksum` | `uint8_t` | 8-bit XOR checksum |

**Actuator Command Packet — `MotorCommand_t` (27 bytes)**
| Field | Type | Description |
| :--- | :--- | :--- |
| `dc1_speed` – `dc3_speed` | `int16_t` | DC motor direction (`>0` fwd, `<0` rev, `0` stop) |
| `master_stepper1_target`, `2` | `int32_t` | Master stepper target channels |
| `slave_stepper1_target`, `2` | `int32_t` | Slave TMC2209 direction (`1`: open, `-1`: close, `0`: stop) |
| `stop_all` | `uint8_t` | Emergency stop flag (`1` halts all actuators) |
| `led_green`, `yellow`, `red` | `uint8_t` | Status tower relay outputs (`0`/`1`) |
| `checksum` | `uint8_t` | 8-bit XOR checksum |

</details>

<details>
<summary><b>2. ESP32 Pinout Summary</b></summary>
<br>

| Node | Peripheral | ESP32 Pins |
| :--- | :--- | :--- |
| **Master** | Orin UART0 / Sensor UART2 | `USB (UART0)` / `RX2: 16, TX2: 17` |
| **Master** | DC Motors 1–3 (RPWM / LPWM) | `32/33`, `25/26`, `27/14` (5 kHz, 8-bit LEDC) |
| **Master** | Status Tower LEDs (G / Y / R) | `21`, `18`, `19` |
| **Motor Slave** | Master UART0 / TMC2209 UART2 | `RX0: 3, TX0: 1` / `RX2: 16, TX2: 17` |
| **Motor Slave** | Stepper 1 & 2 (STEP / DIR) | `23 / 22`, `19 / 18` |
| **Motor Slave** | BTS7960 DC 1–3 (RPWM / LPWM) | `32/33`, `25/26`, `27/14` |
| **Sensor Slave** | Master UART2 / I2C Bus | `RX2: 16, TX2: 17` / `SDA: 21, SCL: 22` |
| **Sensor Slave** | MQ-4 / MQ-7 / Soil 1 & 2 | `36 (VP)`, `39 (VN)`, `34`, `35` |
| **Sensor Slave** | HX711 Scale 1 & 2 (DT / SCK) | `32 / 33`, `25 / 26` |

</details>

<details>
<summary><b>3. Required Libraries & Repository Layout</b></summary>
<br>

**Dependencies (PlatformIO / Arduino IDE — ESP32 Dev Module):**
* **Motor Slave:** `TMCStepper`
* **Sensor Slave:** `HX711`, `Adafruit ADS1X15`, `Adafruit BMP280 Library`, `SparkFun SCD30 Arduino Library`

```text
rover-science-payload-embedded/
├── docs/images/                       # Hardware & ERC deployment photos
├── firmware/
│   ├── master_node/main.cpp           # Orin <-> Slave bridge, DC PWM & status tower
│   ├── motor_slave_node/main.cpp      # BTS7960 DC & TMC2209 StallGuard4 controller
│   └── sensor_slave_node/main.cpp     # Multi-sensor telemetry acquisition
└── hardware/schematics/               # KiCad 9 PDF schematics (V1–V3)
```

</details>

---

## Contributors & License

Developed by **Ufuk Gümüşhan** (Embedded Firmware & Hardware Design) and **Çağrı Özçelikel** (Hardware Design & Integration) for the **GTU Rover Team**.  
Licensed under the [MIT License](LICENSE).