# AI-Powered Autonomous Security Rover

An autonomous 4WD security rover powered by an **ESP32-S3** main controller, an **ESP32-CAM** Wi-Fi video module, a servo-mounted **HC-SR04** ultrasonic scanner, **YOLO11n** real-time object/human detection running on a laptop, **Google Firebase Realtime Database**, and a live web dashboard.

---

## System Architecture

```text
[ESP32-CAM (VGA MJPEG :81/stream)] ──Wi-Fi──► [Laptop: yolo_stream.py (YOLO11n)]
                                                       │
                                       ┌───────────────┴───────────────┐
                                       ▼ (Direct HTTP /event)          ▼ (Firebase RTDB REST)
                        [ESP32-S3 Autonomous Rover] ◄────────► [Firebase RTDB]
                         L298N + SG90 + HC-SR04 + LEDs                 ▲
                                                                       │
                                                            [Web Dashboard (dashboard.html)]
```

---

## Key Features

- **Autonomous Navigation (ESP32-S3)**:
  - Non-blocking 6-state machine (`INITIALIZING`, `PATROLLING`, `SCANNING`, `AVOIDING_OBSTACLE`, `HUMAN_DETECTED`, `ERROR`).
  - Stops on obstacles (`< 30 cm`), scans **Left (`150°`) → Centre (`90°`) → Right (`30°`)** using an SG90 servo + HC-SR04 ultrasonic sensor, and turns toward the clearest path (or waits & rescans if all directions are blocked).
  - Dual-core FreeRTOS architecture: Firebase HTTPS sync runs on **Core 0**, keeping motor control, ultrasonic polling, and local HTTP alerts fast and responsive on **Core 1**.
  - Configurable `STOP_ON_HUMAN` flag (`false` by default: blinks alert LED and updates Firebase while continuing patrol; set to `true` to halt motors when a person is spotted).
- **Live Camera Streaming (ESP32-CAM)**:
  - Single-file low-latency MJPEG server (`640×480` VGA, `TCP_NODELAY`, `CAMERA_GRAB_LATEST`) with automatic fallback Access Point (`RoverCam-AP`) if main Wi-Fi is unavailable.
- **Laptop AI Vision (`yolo_stream.py`)**:
  - Direct zero-buffer MJPEG reader + **YOLO11n** detecting all 80 COCO classes (highlighting humans in red and other objects in green with `LEFT`/`CENTER`/`RIGHT` positioning).
  - Multi-frame confirmation (`CONFIRM_FRAMES = 2`) to prevent single-frame false alarms, automatic timestamped snapshots (`snapshots/`), CSV detection logging (`detections_log.csv`), and non-blocking alerts to the ESP32-S3 and Firebase.
- **Monitoring Dashboard (`dashboard.html`)**:
  - Standalone browser dashboard displaying live ESP32-CAM feed, flash toggle, rover state, ultrasonic distance, and pulsing `HUMAN DETECTED` alerts.

---

## Hardware & Pinout

See [pin_connections.txt](pin_connections.txt) for full wiring details.

### Components
- **ESP32-S3 DevKit** (Main robotics controller)
- **ESP32-CAM (AI-Thinker)** (Wireless camera streaming)
- **L298N Motor Driver** + **4WD Robot Chassis & 4 DC Geared Motors**
- **HC-SR04 Ultrasonic Sensor** + **SG90 Micro Servo**
- **Status & Alert LEDs** (with `220Ω–330Ω` resistors)
- **3S 18650 Battery Pack** (11.1V nominal / 12.6V full, 2000mAh) + **Switch** + **5V Buck Converter**

### ESP32-S3 GPIO Mapping

| Component | Pin | ESP32-S3 GPIO | Notes |
| :--- | :--- | :--- | :--- |
| **L298N** | `ENA / IN1 / IN2` | `GPIO 4 / 5 / 6` | Left motors (PWM + direction) |
| **L298N** | `IN3 / IN4 / ENB` | `GPIO 7 / 8 / 9` | Right motors (direction + PWM) |
| **SG90 Servo** | `Signal (Orange)` | `GPIO 10` | Rotates HC-SR04 |
| **HC-SR04** | `TRIG` | `GPIO 11` | Trigger output |
| **HC-SR04** | `ECHO` | `GPIO 12` | **Use `1kΩ + 2kΩ` voltage divider** (`5V → 3.3V`) |
| **LEDs** | `Status / Alert` | `GPIO 13 / 14` | Via `220Ω–330Ω` resistors to `GND` |

### Power Distribution
- **3S Battery → Switch** feeds both `L298N 12V` and `Buck Converter IN+` (shared `GND`).
- **L298N `5V`** powers **ESP32-S3** + **HC-SR04**.
- **Buck Converter `OUT+ (5.0V)`** powers **ESP32-CAM** (`5V` top-left pin) + **SG90 Servo** (`Red`).
- Keep `L298N 5V` and `Buck OUT+` rails separate, with **all `GND` pins tied together**.

---

## Project Structure

```text
AI_Security_Rover/
├── esp32_cam_rover/
│   └── esp32_cam_rover.ino   # ESP32-CAM low-latency MJPEG stream server
├── esp32_s3_rover/
│   └── esp32_s3_rover.ino    # ESP32-S3 autonomous patrol & Firebase firmware
├── yolo_stream.py            # Laptop YOLO11n detection, logging & alert script
├── dashboard.html            # Live monitoring web dashboard
├── pin_connections.txt       # Complete hardware wiring & pin reference
├── requirements.txt          # Python dependencies
├── detections_log.csv        # Sample human detection log
└── snapshots/                # Sample human detection snapshots
```

---

## Setup & Usage

### 1. Firebase Realtime Database
1. Create a Firebase Realtime Database in the [Firebase Console](https://console.firebase.google.com/).
2. Copy your Database URL (without trailing `/`) and replace `YOUR_FIREBASE_RTDB_URL` in:
   - `esp32_s3_rover/esp32_s3_rover.ino`
   - `yolo_stream.py`
   - `dashboard.html`

### 2. Flash the ESP32-CAM
1. Open `esp32_cam_rover/esp32_cam_rover.ino` in Arduino IDE.
2. Set `WIFI_SSID` and `WIFI_PASSWORD` (2.4 GHz Wi-Fi or mobile hotspot).
3. Select **Board**: `AI Thinker ESP32-CAM`, **Partition Scheme**: `Huge APP (3MB No OTA/1MB SPIFFS)`, and upload.
4. Note the printed stream URL (`http://<CAM_IP>:81/stream`) in Serial Monitor (`115200` baud).

### 3. Flash the ESP32-S3
1. Install **`ESP32Servo`** from Arduino IDE Library Manager.
2. Open `esp32_s3_rover/esp32_s3_rover.ino`, set your Wi-Fi & Firebase URL, select **ESP32S3 Dev Module**, and upload.
3. Note the printed **Rover IP** (`http://<ROVER_IP>`) in Serial Monitor (`115200` baud).

### 4. Run YOLO11n on Laptop
```bash
python -m venv venv
# Windows:
.\venv\Scripts\activate
pip install -r requirements.txt
```
Update `STREAM_URL` and `ESP32_ROVER_URL` in `yolo_stream.py`, then run:
```bash
python yolo_stream.py
```
Controls: press **`q`** to quit, **`s`** to save a manual snapshot.

### 5. Open the Dashboard
Double-click `dashboard.html` in Chrome/Edge, enter your ESP32-CAM stream URL, and click **Connect**.
