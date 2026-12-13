# ESP32 2-Axis Pan-Tilt Laser Targeting Gimbal

![Platform](https://img.shields.io/badge/Platform-ESP32-blue?logo=espressif)
![Framework](https://img.shields.io/badge/Framework-Arduino%20%2F%20PlatformIO-orange?logo=platformio)
![Drivers](https://img.shields.io/badge/Drivers-2x%20TMC2209%20(1%2F64)-lightgrey)
![Competition](https://img.shields.io/badge/Competition-TEKNOFEST%20UGV-red)
![License](https://img.shields.io/badge/License-MIT-green)

Embedded firmware for a 2-axis (Pan-Tilt) laser targeting and gimbal control system developed for the **TEKNOFEST Unmanned Ground Vehicle (UGV / İKA)** competition. The ESP32 acts as a deterministic low-level motion controller receiving visual tracking error packets from an **NVIDIA Jetson Orin** over UART and executing precision targeting and firing sequences.

---

## Engineering Requirements & Design Decisions

The firmware architecture is directly driven by strict competition rules:

1. **45% Incline Ramp Stability (Hardware Holding Torque Lock):**  
   To prevent the gimbal from back-driving or drifting under gravity on a 45% incline, the shared `MOTORS_EN_PIN` (GPIO 25) of both TMC2209 drivers is held permanently `LOW` in hardware. `AccelStepper::setEnablePin()` is intentionally **not** used so the library never de-energizes motor coils after reaching a target.
2. **Minimum 1.0 s Zero-Motion Firing Rule (Non-Blocking FSM):**  
   Once locked onto the circular target at ≥10 m, the system transitions into `FIRE_STATE`. All incoming UART motion commands are ignored, stepper `run()` calls are halted (while holding torque remains active), a **250 ms** mechanical vibration settling window executes, and the relay-controlled laser fires continuously for **1100 ms** (providing a 100 ms safety margin above the 1.0 s requirement).
3. **High-Resolution 10 m Targeting (1/64 Microstepping):**  
   Both NEMA 17 steppers are driven in 1:1 direct-drive mode with TMC2209 drivers configured to **1/64 microstepping** (`MS2 = VCC_IO`, `MS1 = GND`) to achieve sub-centimeter resolution at 10 meters without external gear backlash.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Jetson["NVIDIA Jetson Orin (Vision)"]
        CAM["USB Camera"] --> CV["Target Detection &<br/>Error Calculation"]
    end

    subgraph ESP32["ESP32 Gimbal Controller"]
        UART["Non-Blocking UART Parser<br/>115200 baud | &lt;dx,dy,fire&gt;"]
        FSM["Finite State Machine<br/>TRACKING / FIRE"]
        STEP["AccelStepper Motion Engine"]
        UART --> FSM --> STEP
    end

    subgraph HW["Actuators & Payload"]
        TMC1["TMC2209 (Pan)<br/>1/64 Microstep"] --> M1["NEMA 17 (Pan)"]
        TMC2["TMC2209 (Tilt)<br/>1/64 Microstep"] --> M2["NEMA 17 (Tilt)"]
        EN["Shared EN Pin (GPIO 25)<br/>Held Permanently LOW"] -.-> TMC1 & TMC2
        RELAY["Relay Module"] --> LASER["Targeting Laser"]
    end

    CV -- "UART TX" --> UART
    STEP -- "STEP / DIR" --> TMC1 & TMC2
    FSM -- "GPIO 33" --> RELAY
```

---

## Finite State Machine (FSM)

```mermaid
stateDiagram-v2
    [*] --> TRACKING_STATE
    TRACKING_STATE --> TRACKING_STATE : Packet &lt;dx,dy,0&gt; / Update stepper targets & run()
    TRACKING_STATE --> FIRE_STATE : Packet &lt;dx,dy,1&gt; / Start timer, halt run()
    
    state FIRE_STATE {
        [*] --> Settling : 0 - 250 ms (Motors locked, damp vibration)
        Settling --> Firing : 250 - 1350 ms (LASER_PIN = HIGH)
        Firing --> [*] : &gt; 1350 ms (LASER_PIN = LOW)
    }

    FIRE_STATE --> TRACKING_STATE : Sequence Complete
```

---

## 10-Meter Precision Analysis

With standard **1.8° NEMA 17** stepper motors ($200\text{ full steps/rev}$), **1:1 direct drive**, and TMC2209 **1/64 microstepping**:

* **Steps per Revolution:** $200 \times 64 = 12{,}800\text{ microsteps/rev}$
* **Angular Resolution ($\Delta\theta$):** $\frac{360^\circ}{12{,}800} = 0.028125^\circ \approx 4.909 \times 10^{-4}\text{ rad}$
* **Linear Resolution at 10 m ($\Delta s$):** $1000\text{ cm} \times \tan(0.028125^\circ) \approx \mathbf{0.49\text{ cm}\;(4.91\text{ mm})}$

> *Note: This represents the theoretical electrical step resolution. TMC2209's internal 256-microstep MicroPlyer interpolation further smooths physical transitions.*

---

## Hardware & Pinout

| Signal | ESP32 GPIO | Connected To | Notes |
| :--- | :---: | :--- | :--- |
| `PAN_STEP_PIN` | `12` | Pan TMC2209 `STEP` | 1/64 microstep (`MS2=VCC_IO, MS1=GND`) |
| `PAN_DIR_PIN` | `14` | Pan TMC2209 `DIR` | Pan axis direction |
| `TILT_STEP_PIN` | `27` | Tilt TMC2209 `STEP` | 1/64 microstep (`MS2=VCC_IO, MS1=GND`) |
| `TILT_DIR_PIN` | `26` | Tilt TMC2209 `DIR` | Tilt axis direction |
| `MOTORS_EN_PIN` | `25` | Both TMC2209 `EN` | Active-LOW, held permanently `LOW` for holding torque |
| `LASER_PIN` | `33` | Laser Relay `IN` | Active-HIGH trigger |
| `UART0 (USB)` | `TX/RX` | Jetson Orin | 115200 baud, `<dx,dy,fire>` ASCII framing |

### Hardware Photos

| 2-Axis Pan-Tilt Gimbal Assembly | Dual TMC2209 Driver Perfboard |
| :---: | :---: |
| ![Gimbal Assembly](docs/images/gimbal_assembly.jpg) | ![Driver Perfboard](docs/images/driver_perfboard.jpg) |

---

## UART Communication Protocol

* **Baud Rate:** `115200` (8N1)
* **Packet Format:** `<dx,dy,fire>`
  * `dx` *(int)*: Relative microstep error for the **Pan** axis.
  * `dy` *(int)*: Relative microstep error for the **Tilt** axis.
  * `fire` *(0 or 1)*: `0` for continuous tracking, `1` to trigger the locked firing sequence.
* **Example:** `<15,-8,0>` moves Pan +15 microsteps and Tilt -8 microsteps; `<0,0,1>` locks the gimbal and fires the laser.

---

## Build & Flash (PlatformIO)

```bash
cd firmware
pio run --target upload
pio device monitor -b 115200
```

## License

This project is licensed under the [MIT License](LICENSE).