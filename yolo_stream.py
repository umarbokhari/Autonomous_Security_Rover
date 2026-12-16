"""
AI-Powered Autonomous Security Rover - Laptop YOLO11n Vision & Alert System

Features:
  - Zero-buffer direct MJPEG reader for ESP32-CAM (:81/stream)
  - Real-time YOLO11n detection (distinguishes humans from other objects)
  - Multi-frame confirmation (prevents single-frame false alarms)
  - Automatic timestamped screenshots & CSV detection log
  - Non-blocking alerts to ESP32-S3 (direct HTTP) and/or Google Firebase RTDB

Run:
    .\\venv\\Scripts\\python.exe yolo_stream.py

Controls: press  q  in the video window to quit,  s  to save a manual snapshot.
"""

import csv
import json
import os
import threading
import time
import urllib.request
from datetime import datetime

import cv2
import numpy as np
from ultralytics import YOLO

# ============================ SETTINGS ======================================
# ESP32-CAM stream URL (check Arduino Serial Monitor for the ESP32-CAM IP)
STREAM_URL = "http://10.66.112.84:81/stream"

# Optional: ESP32-S3 Rover IP for instant direct Wi-Fi alerts (e.g. "http://192.168.43.50")
# Leave "" if not connected yet.
ESP32_ROVER_URL = "http://10.66.112.103"

# Optional: Google Firebase Realtime Database URL (no trailing slash), e.g.:
#   "https://my-rover-default-rtdb.firebaseio.com"
FIREBASE_DB_URL  = "YOUR_FIREBASE_RTDB_URL"
FIREBASE_AUTH    = ""       # Optional auth token (leave "" in Test Mode)

MODEL_PATH       = "yolo11n.pt"
CONF             = 0.45     # Minimum confidence (0-1)
IMG_SIZE         = 320      # Inference size (fast on CPU)
DEVICE           = None     # None = auto
CLASSES          = None     # None = detect all 80 COCO classes

# Security confirmation logic (prevents single-frame false alarms)
CONFIRM_FRAMES          = 2     # Consecutive frames with a person to confirm alert
RESUME_CLEAR_SEC        = 1.5   # Seconds with no person before resuming rover patrol
SCREENSHOT_COOLDOWN_SEC = 5.0   # Minimum seconds between auto-saved human screenshots

SNAPSHOT_DIR = "snapshots"
LOG_CSV_PATH = "detections_log.csv"
# ============================================================================


class LatestFrameReader:
    """Reads the ESP32-CAM MJPEG stream in a background thread and keeps ONLY the newest frame."""

    def __init__(self, url: str):
        self.url = url
        self.frame = None
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            try:
                req = urllib.request.urlopen(self.url, timeout=5)
                print(f"[CAM] Stream connected: {self.url}")
                buf = bytearray()
                while self.running:
                    chunk = req.read(8192)
                    if not chunk:
                        print("[CAM] Stream lost, reconnecting...")
                        break
                    buf.extend(chunk)
                    end = buf.rfind(b"\xff\xd9")
                    if end == -1:
                        continue
                    start = buf.rfind(b"\xff\xd8", 0, end)
                    if start == -1:
                        del buf[:end + 2]
                        continue
                    jpg = bytes(buf[start:end + 2])
                    del buf[:end + 2]
                    frame = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if frame is not None:
                        with self.lock:
                            self.frame = frame
            except Exception:
                print("[CAM] Can't open stream, retrying in 2s...")
                time.sleep(2)

    def read(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def stop(self):
        self.running = False


def _http_send_async(url: str, method: str = "GET", payload: dict | None = None):
    """Fire-and-forget HTTP request on a daemon thread so network latency never slows YOLO."""
    def _worker():
        try:
            data = json.dumps(payload).encode("utf-8") if payload is not None else None
            headers = {"Content-Type": "application/json"} if data is not None else {}
            req = urllib.request.Request(url, data=data, headers=headers, method=method)
            with urllib.request.urlopen(req, timeout=2):
                pass
        except Exception as e:
            print(f"[NET] Warning ({url}): {e}")

    threading.Thread(target=_worker, daemon=True).start()


def notify_rover_and_firebase(human_active: bool, conf: float = 0.0, position: str = "CENTER"):
    """Notify ESP32-S3 directly over Wi-Fi and/or update Google Firebase RTDB."""
    if ESP32_ROVER_URL:
        flag = "1" if human_active else "0"
        _http_send_async(f"{ESP32_ROVER_URL.rstrip('/')}/event?human={flag}", method="GET")

    if FIREBASE_DB_URL:
        base = FIREBASE_DB_URL.rstrip("/")
        auth = f"?auth={FIREBASE_AUTH}" if FIREBASE_AUTH else ""
        _http_send_async(
            f"{base}/rover/control.json{auth}",
            method="PATCH",
            payload={"led_alert": human_active},
        )
        if human_active:
            _http_send_async(
                f"{base}/rover/detections.json{auth}",
                method="PATCH",
                payload={
                    "label": "person",
                    "confidence": round(conf, 2),
                    "position": position,
                    "timestamp": int(time.time()),
                },
            )


def ensure_log_file():
    if not os.path.exists(LOG_CSV_PATH):
        with open(LOG_CSV_PATH, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["timestamp", "label", "confidence", "position", "screenshot"])


def log_human_detection(conf: float, position: str, screenshot_path: str):
    ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    with open(LOG_CSV_PATH, "a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([ts, "person", f"{conf:.2f}", position, screenshot_path])


def main():
    os.makedirs(SNAPSHOT_DIR, exist_ok=True)
    ensure_log_file()

    print("[AI] Loading YOLO11n...")
    model = YOLO(MODEL_PATH)

    reader = LatestFrameReader(STREAM_URL)
    fps = 0.0
    last_time = time.time()

    consecutive_human_frames = 0
    human_alert_active = False
    last_human_seen_time = 0.0
    last_screenshot_time = 0.0

    while True:
        frame = reader.read()
        if frame is None:
            cv2.waitKey(50)
            continue

        results = model.predict(
            frame,
            imgsz=IMG_SIZE,
            conf=CONF,
            classes=CLASSES,
            device=DEVICE,
            verbose=False,
        )
        result = results[0]
        annotated = frame.copy()
        height, width = annotated.shape[:2]

        person_found = False
        best_person_conf = 0.0
        best_person_pos = "CENTER"

        # Draw boxes: RED for humans, GREEN for all other objects
        if result.boxes is not None:
            for box in result.boxes:
                cls_id = int(box.cls[0])
                conf_val = float(box.conf[0])
                label_name = result.names[cls_id]
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())

                cx = (x1 + x2) // 2
                pos = "LEFT" if cx < width / 3 else ("RIGHT" if cx > 2 * width / 3 else "CENTER")

                is_human = (cls_id == 0)  # COCO class 0 = person
                color = (0, 0, 255) if is_human else (0, 220, 0)
                thickness = 3 if is_human else 2

                cv2.rectangle(annotated, (x1, y1), (x2, y2), color, thickness)
                text = f"{label_name.upper() if is_human else label_name} {conf_val:.0%} ({pos})"
                cv2.putText(
                    annotated, text, (x1, max(y1 - 8, 22)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2,
                )

                if is_human:
                    person_found = True
                    if conf_val > best_person_conf:
                        best_person_conf = conf_val
                        best_person_pos = pos

        # Multi-frame confirmation & resume logic
        now = time.time()
        if person_found:
            last_human_seen_time = now
            consecutive_human_frames += 1

            if not human_alert_active and consecutive_human_frames >= CONFIRM_FRAMES:
                human_alert_active = True
                snap_path = ""
                if now - last_screenshot_time >= SCREENSHOT_COOLDOWN_SEC:
                    ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
                    snap_path = os.path.join(SNAPSHOT_DIR, f"human_{ts_str}.jpg")
                    cv2.imwrite(snap_path, annotated)
                    last_screenshot_time = now

                log_human_detection(best_person_conf, best_person_pos, snap_path)
                notify_rover_and_firebase(True, best_person_conf, best_person_pos)
                print(
                    f"[ALERT] HUMAN DETECTED ({best_person_conf:.0%}, {best_person_pos}) "
                    f"| Alert sent | Snap: {snap_path or 'cooldown'}"
                )
        else:
            consecutive_human_frames = 0
            if human_alert_active and (now - last_human_seen_time >= RESUME_CLEAR_SEC):
                human_alert_active = False
                notify_rover_and_firebase(False)
                print("[ALERT] Area clear -> Alert cleared")

        # Status HUD & Human Detected notification banner
        fps = 0.9 * fps + 0.1 * (1.0 / max(now - last_time, 1e-6))
        last_time = now
        cv2.putText(
            annotated, f"{fps:.1f} FPS", (8, 22),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2,
        )

        if human_alert_active:
            cv2.rectangle(annotated, (0, height - 36), (width, height), (0, 0, 200), -1)
            cv2.putText(
                annotated, "HUMAN DETECTED - ALERT ACTIVE", (10, height - 11),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2,
            )

        cv2.imshow("AI Security Rover - YOLO11n", annotated)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("s"):
            path = os.path.join(SNAPSHOT_DIR, f"manual_{int(now)}.jpg")
            cv2.imwrite(path, annotated)
            print("[SNAP] Saved", path)

    if human_alert_active:
        notify_rover_and_firebase(False)
    reader.stop()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
