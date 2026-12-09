# ESP32 3-Axis Gimbal Controller & Wi-Fi Telemetry Dashboard

A self-contained 3-axis servo gimbal firmware for the **ESP32** using an **MPU-6500 / MPU-6050** IMU and an embedded, offline-capable **Wi-Fi Access Point Web Dashboard**.

---

## Features

- **100 Hz Deterministic Control Loop:** Complementary filter fusion for drift-free Roll and Pitch plus deadband-filtered gyro integration for Yaw.
- **Direct Register-Level IMU Driver:** Communicates directly over 400 kHz I2C (`0x68`) with built-in ~41 Hz Digital Low-Pass Filter (DLPF) and automatic startup gyro bias calibration—compatible with both genuine MPU-6050 (`WHO_AM_I = 0x68`) and remarked MPU-6500 (`WHO_AM_I = 0x70`) modules without library ID lockouts.
- **Standalone Wi-Fi Access Point:** Hosts its own local network (`Gimbal_Control_AP`) and serves a responsive web interface at `http://192.168.4.1` with zero external internet dependencies.
- **Three Operating Modes:**
  - **Mode 0 (Manual Sliders):** Direct target angle control + mechanical trim offsets.
  - **Mode 1 (Stabilize — IMU on Base):** Feedforward compensation when the IMU is mounted on the stationary handle/frame.
  - **Mode 2 (Stabilize — IMU on Camera):** Closed-loop proportional stabilization (`Kp` tunable live) when the IMU is mounted directly on the moving camera tray.
- **Live Oscilloscope Graph & CSV Logging:** Real-time 6-channel HTML5 `<canvas>` waveform comparing IMU angles against servo outputs, plus one-click CSV telemetry recording and export (`gimbal_telemetry_log.csv`).

---

## Archive Structure

```text
ESP32_3Axis_Gimbal.zip
├── ESP32_3Axis_Gimbal/
│   └── ESP32_3Axis_Gimbal.ino   # Main ESP32 firmware + embedded web UI
└── README.md                    # Wiring, installation, and tuning guide
```

---

## Hardware Pinout

| Component | Pin / Wire | ESP32 GPIO / Rail | Notes |
| :--- | :--- | :--- | :--- |
| **MPU-6500 / MPU-6050** | `VCC` | `3.3V` (or `5V` if board has LDO) | I2C Address `0x68` |
| **MPU-6500 / MPU-6050** | `GND` | `GND` | Common ground |
| **MPU-6500 / MPU-6050** | `SDA` | **GPIO 21** | 400 kHz Fast I2C |
| **MPU-6500 / MPU-6050** | `SCL` | **GPIO 22** | 400 kHz Fast I2C |
| **Servo 1 (Yaw)** | Signal (Orange/Yellow) | **GPIO 25** | 50 Hz PWM (`500–2500 µs`) |
| **Servo 2 (Pitch)** | Signal (Orange/Yellow) | **GPIO 26** | 50 Hz PWM (`500–2500 µs`) |
| **Servo 3 (Roll)** | Signal (Orange/Yellow) | **GPIO 27** | 50 Hz PWM (`500–2500 µs`) |
| **All 3 Servos** | Power (`VCC` / Red) | **External 5V–6V (2A–3A)** | Do not power 3 servos from ESP32 `5V` pin |
| **All 3 Servos** | Ground (`GND` / Brown) | **External GND + ESP32 GND** | Tie grounds together to prevent jitter |

> **Critical Power Rule:** Always power the three servo motors from a dedicated 5V–6V (2A–3A) external supply or buck converter, and connect the external supply's negative terminal (`GND`) to an ESP32 `GND` pin.

---

## Software Setup & Flashing

1. **Install Arduino ESP32 Board Support:**
   - Open Arduino IDE → **Tools → Board → Boards Manager**, search for **`esp32`** (by Espressif Systems), and install it.
2. **Install Required Library:**
   - Open **Sketch → Include Library → Manage Libraries**, search for **`ESP32Servo`** (by Kevin Harrington), and click **Install**.
   - *(All other libraries—`WiFi.h`, `WebServer.h`, `Wire.h`, and `math.h`—are included in the ESP32 Arduino core).*
3. **Open & Upload:**
   - Extract the ZIP archive and open `ESP32_3Axis_Gimbal/ESP32_3Axis_Gimbal.ino` in Arduino IDE.
   - Select **Board:** `ESP32 Dev Module` and your board's **COM Port**, then click **Upload**.

---

## First-Time Startup & Tuning Workflow

1. **Power Up Stationary:** Keep the gimbal still for ~2 seconds on boot while the firmware averages 300 gyro samples to eliminate zero-rate drift.
2. **Connect to the Dashboard:**
   - Connect your phone or laptop to Wi-Fi SSID: **`Gimbal_Control_AP`**
   - Password: **`12345678`**
   - Open a browser and navigate to: **`http://192.168.4.1`**
3. **Set Safety Limits & Center Trims:**
   - Adjust **Min Servo Limit (°)** and **Max Servo Limit (°)** so the gimbal arms cannot collide with physical frame stops.
   - In **Mode 0 (Manual Sliders)**, use the **Center Trim Offset** sliders to level each axis if a servo horn sits slightly off-center on its spline teeth.
4. **Enable Stabilization:**
   - Select **Mode 1** if your IMU is fixed to the handle/base, or **Mode 2** if your IMU is mounted on the moving camera tray.
   - Tilt the gimbal gently on each axis. If any servo moves *with* the tilt instead of counteracting it, check **Invert Direction** on that axis's card.
   - For **Mode 2**, gradually adjust **Camera Loop Gain (`Kp`)** until stabilization is smooth and responsive without oscillation.
