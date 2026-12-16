/*
 * AI-Powered Autonomous Security Rover - ESP32-S3 Main Controller
 * (Pure Autonomous Patrol Mode — No Manual Driving)
 *
 * Pinout (matches pin_connections.txt):
 *   L298N:   ENA=4, IN1=5, IN2=6, IN3=7, IN4=8, ENB=9
 *   SG90:    Signal=10 (rotates HC-SR04)
 *   HC-SR04: TRIG=11, ECHO=12 (use 1k + 2k voltage divider on ECHO!)
 *   LEDs:    Status=13, Intruder Alert=14
 *
 * Library required in Arduino IDE:
 *   - ESP32Servo (by Kevin Harrington / John K. Bennett)
 *
 * 6-State Non-Blocking Autonomous State Machine:
 *   INITIALIZING -> PATROLLING -> SCANNING -> AVOIDING_OBSTACLE -> PATROLLING
 *   Any state    -> HUMAN_DETECTED (stops & alerts, resumes when cleared)
 *   Sensor fail  -> ERROR (safe motor stop)
 */

#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ESP32Servo.h>

// ===================== WIFI & FIREBASE SETTINGS =====================
const char* WIFI_SSID     = "Huh";
const char* WIFI_PASSWORD = "12345123";

// Firebase Realtime Database URL (NO trailing slash)
const char* FIREBASE_HOST = "YOUR_FIREBASE_RTDB_URL";
const char* FIREBASE_AUTH = ""; // Leave "" in Test Mode
// ====================================================================

// ===================== PIN DEFINITIONS ==============================
#define ENA             4
#define IN1             5
#define IN2             6
#define IN3             7
#define IN4             8
#define ENB             9

#define SERVO_PIN       10
#define TRIG_PIN        11
#define ECHO_PIN        12

#define LED_STATUS_PIN  13
#define LED_ALERT_PIN   14

// ===================== AUTONOMOUS TUNING ============================
// Set to true once your HC-SR04 ECHO voltage divider (1k + 2k) is wired
const bool  ULTRASONIC_ENABLED   = true;
// Set to true if you want the rover to stop motors when a human is detected
const bool  STOP_ON_HUMAN        = false;

// Motor direction calibration (4WD motors are mirror-mounted on left vs right).
// If the rover goes BACKWARD instead of FORWARD, flip BOTH booleans below.
const bool  INVERT_LEFT_MOTORS   = true;
const bool  INVERT_RIGHT_MOTORS  = false;

// Cap PWM below 255 to protect 6V TT motors on a 3S (11.1V-12.6V) battery
const int   MOTOR_SPEED          = 175;  // 0-255
const int   TURN_SPEED           = 170;
const float OBSTACLE_CM          = 30.0; // Stop & scan if closer than 30 cm (extra margin for braking)
const int   SERVO_CENTER         = 90;
const int   SERVO_LEFT           = 150;
const int   SERVO_RIGHT          = 30;

const unsigned long SCAN_SETTLE_MS       = 380;  // Servo settle time per angle
const unsigned long TURN_DURATION_MS     = 420;  // Turn duration left/right
const unsigned long RETRY_SCAN_MS        = 1500; // Wait before rescanning if all blocked
const unsigned long SENSOR_INTERVAL_MS   = 40;   // Ultrasonic polling interval (fast reaction)
const unsigned long FIREBASE_SYNC_MS     = 500;  // Firebase alert check interval (background task)
const unsigned long TELEMETRY_PUSH_MS    = 3000; // Firebase telemetry push interval
const int           MAX_SENSOR_FAILURES  = 8;    // Consecutive timeouts -> ERROR

// ===================== STATE MACHINE ================================
enum RoverState {
  STATE_INITIALIZING,
  STATE_PATROLLING,
  STATE_SCANNING,
  STATE_AVOIDING_OBSTACLE,
  STATE_HUMAN_DETECTED,
  STATE_ERROR
};

enum ScanStep {
  SCAN_TO_LEFT,
  SCAN_TO_CENTER,
  SCAN_TO_RIGHT,
  SCAN_DECIDE
};

enum AvoidAction {
  AVOID_NONE,
  AVOID_TURN_LEFT,
  AVOID_TURN_RIGHT,
  AVOID_WAIT_RETRY
};

const char* stateToString(RoverState s) {
  switch (s) {
    case STATE_INITIALIZING:      return "INITIALIZING";
    case STATE_PATROLLING:        return "PATROLLING";
    case STATE_SCANNING:          return "SCANNING";
    case STATE_AVOIDING_OBSTACLE: return "AVOIDING_OBSTACLE";
    case STATE_HUMAN_DETECTED:    return "HUMAN_DETECTED";
    case STATE_ERROR:             return "ERROR";
    default:                      return "UNKNOWN";
  }
}

// ===================== RUNTIME VARIABLES ============================
Servo     scanServo;
WebServer localServer(80);

RoverState  roverState     = STATE_INITIALIZING;
ScanStep    scanStep       = SCAN_TO_LEFT;
AvoidAction avoidAction    = AVOID_NONE;

bool   patrolActive        = true;  // Autonomous patrol enabled by default
volatile bool humanDetected = false; // Written by HTTP handler & Firebase task (core 0)
volatile unsigned long lastHttpEventMs = 0; // When the laptop last sent a direct /event
int    servoAngle          = SERVO_CENTER;
float  lastDistanceCm      = 100.0;
float  distLeft            = 0.0;
float  distCenter          = 0.0;
float  distRight           = 0.0;
int    sensorFailCount     = 0;
String lastErrorMsg        = "";

unsigned long stateTimerMs       = 0;
unsigned long lastSensorReadMs   = 0;
unsigned long lastDistPrintMs    = 0;
unsigned long lastAlertBlinkMs   = 0;
bool          alertLedState      = false;

// ===================== MOTOR CONTROL ================================
// dir: +1 = forward, -1 = backward, 0 = stop
void driveSide(int pinA, int pinB, int enPin, int dir, int speed, bool invert) {
  if (dir == 0 || speed <= 0) {
    digitalWrite(pinA, LOW);
    digitalWrite(pinB, LOW);
    analogWrite(enPin, 0);
    return;
  }
  int effectiveDir = invert ? -dir : dir;
  digitalWrite(pinA, effectiveDir > 0 ? HIGH : LOW);
  digitalWrite(pinB, effectiveDir > 0 ? LOW  : HIGH);
  analogWrite(enPin, speed);
}

void stopMotors() {
  driveSide(IN1, IN2, ENA, 0, 0, INVERT_LEFT_MOTORS);
  driveSide(IN3, IN4, ENB, 0, 0, INVERT_RIGHT_MOTORS);
}

void moveForward(int speed = MOTOR_SPEED) {
  driveSide(IN1, IN2, ENA, +1, speed, INVERT_LEFT_MOTORS);
  driveSide(IN3, IN4, ENB, +1, speed, INVERT_RIGHT_MOTORS);
}

void moveBackward(int speed = MOTOR_SPEED) {
  driveSide(IN1, IN2, ENA, -1, speed, INVERT_LEFT_MOTORS);
  driveSide(IN3, IN4, ENB, -1, speed, INVERT_RIGHT_MOTORS);
}

void turnLeft(int speed = TURN_SPEED) {
  driveSide(IN1, IN2, ENA, -1, speed, INVERT_LEFT_MOTORS);
  driveSide(IN3, IN4, ENB, +1, speed, INVERT_RIGHT_MOTORS);
}

void turnRight(int speed = TURN_SPEED) {
  driveSide(IN1, IN2, ENA, +1, speed, INVERT_LEFT_MOTORS);
  driveSide(IN3, IN4, ENB, -1, speed, INVERT_RIGHT_MOTORS);
}

// ===================== SERVO & ULTRASONIC ===========================
void setServoAngle(int angle) {
  angle = constrain(angle, 20, 160);
  if (angle != servoAngle) {
    scanServo.write(angle);
    servoAngle = angle;
  }
}

// Returns distance in cm (250.0 if clear/out-of-range, -1.0 if ECHO pin is stuck HIGH)
float readDistanceCm() {
  if (!ULTRASONIC_ENABLED) return 100.0f;

  // Detect stuck-HIGH HC-SR04 lockup
  if (digitalRead(ECHO_PIN) == HIGH) {
    delayMicroseconds(200);
    if (digitalRead(ECHO_PIN) == HIGH) return -1.0f;
  }

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, 15000); // 15ms timeout (~2.5m) keeps loop fast
  if (duration == 0) return 250.0f;               // Open space / out of range = clear
  float cm = (duration * 0.0343f) / 2.0f;
  if (cm < 2.0f) return 250.0f;                   // Ignore <2cm noise spikes
  return cm;
}

// ===================== STATE TRANSITIONS ============================
void enterState(RoverState nextState, const String& reason = "") {
  if (roverState == nextState) return;
  roverState   = nextState;
  stateTimerMs = millis();

  Serial.printf("[STATE] -> %s", stateToString(nextState));
  if (reason.length() > 0) Serial.printf(" (%s)", reason.c_str());
  Serial.println();

  if (nextState == STATE_SCANNING) {
    stopMotors();
    scanStep = SCAN_TO_LEFT;
    setServoAngle(SERVO_LEFT);
  } else if (nextState == STATE_HUMAN_DETECTED) {
    stopMotors();
    setServoAngle(SERVO_CENTER);
  } else if (nextState == STATE_ERROR) {
    stopMotors();
    lastErrorMsg = reason;
    digitalWrite(LED_ALERT_PIN, HIGH);
  } else if (nextState == STATE_PATROLLING) {
    setServoAngle(SERVO_CENTER);
  }
}

// ===================== LOCAL HTTP SERVER ============================
void setupLocalHttpServer() {
  // Laptop YOLO11n calls: /event?human=1  or  /event?human=0
  localServer.on("/event", HTTP_GET, []() {
    if (localServer.hasArg("human")) {
      humanDetected = (localServer.arg("human") == "1" || localServer.arg("human") == "true");
      lastHttpEventMs = millis();
      if (humanDetected && STOP_ON_HUMAN) stopMotors(); // React instantly only if configured to stop
      Serial.printf("[HTTP] Human event -> %s\n", humanDetected ? "DETECTED" : "CLEARED");
    }
    localServer.sendHeader("Access-Control-Allow-Origin", "*");
    localServer.send(200, "text/plain", "OK");
  });

  // Emergency pause/resume from browser or app
  localServer.on("/stop", HTTP_GET, []() {
    patrolActive = false;
    stopMotors();
    Serial.println("[HTTP] Patrol PAUSED");
    localServer.sendHeader("Access-Control-Allow-Origin", "*");
    localServer.send(200, "text/plain", "PAUSED");
  });

  localServer.on("/start", HTTP_GET, []() {
    patrolActive = true;
    if (roverState == STATE_ERROR) {
      sensorFailCount = 0;
      enterState(STATE_PATROLLING, "restarted via HTTP");
    }
    Serial.println("[HTTP] Patrol RESUMED");
    localServer.sendHeader("Access-Control-Allow-Origin", "*");
    localServer.send(200, "text/plain", "PATROLLING");
  });

  // Live status JSON
  localServer.on("/status", HTTP_GET, []() {
    String json = "{\"state\":\"" + String(stateToString(roverState)) +
                  "\",\"patrol\":" + String(patrolActive ? "true" : "false") +
                  ",\"distance_cm\":" + String(lastDistanceCm, 1) +
                  ",\"human_detected\":" + String(humanDetected ? "true" : "false") +
                  ",\"error\":\"" + lastErrorMsg + "\"}";
    localServer.sendHeader("Access-Control-Allow-Origin", "*");
    localServer.send(200, "application/json", json);
  });

  localServer.begin();
}

// ===================== FIREBASE REST HELPERS ========================
bool firebaseEnabled() {
  return strlen(FIREBASE_HOST) > 10 && WiFi.status() == WL_CONNECTED;
}

String buildFirebaseUrl(const char* path) {
  String url = String(FIREBASE_HOST) + String(path) + ".json";
  if (strlen(FIREBASE_AUTH) > 0) url += "?auth=" + String(FIREBASE_AUTH);
  return url;
}

String extractJsonValue(const String& json, const String& key) {
  String pattern = "\"" + key + "\":";
  int idx = json.indexOf(pattern);
  if (idx == -1) return "";
  idx += pattern.length();
  while (idx < (int)json.length() && json[idx] == ' ') idx++;
  if (idx >= (int)json.length()) return "";

  if (json[idx] == '"') {
    int endIdx = json.indexOf('"', idx + 1);
    return (endIdx == -1) ? "" : json.substring(idx + 1, endIdx);
  }
  int endIdx = idx;
  while (endIdx < (int)json.length() && json[endIdx] != ',' && json[endIdx] != '}') endIdx++;
  return json.substring(idx, endIdx);
}

void syncFromFirebase() {
  if (!firebaseEnabled()) return;

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.setTimeout(1500);

  if (http.begin(client, buildFirebaseUrl("/rover/control"))) {
    if (http.GET() == 200) {
      String payload = http.getString();

      // Sync YOLO human alert from Firebase ONLY when it changes, so a stale
      // Firebase value never overrides a newer direct HTTP /event from the laptop
      static String lastFbAlert = "";
      String alertStr = extractJsonValue(payload, "led_alert");
      if ((alertStr == "true" || alertStr == "false") && alertStr != lastFbAlert) {
        lastFbAlert = alertStr;
        // Direct HTTP from the laptop is faster and always wins. Firebase writes
        // can arrive seconds late and would re-stop the rover after it resumed,
        // so only use Firebase alerts if no direct /event came in the last 30 s.
        if (lastHttpEventMs == 0 || millis() - lastHttpEventMs > 30000) {
          humanDetected = (alertStr == "true");
        }
      }
    }
    http.end();
  }
}

void pushTelemetryToFirebase() {
  if (!firebaseEnabled()) return;

  WiFiClientSecure client;
  client.setInsecure();
  HTTPClient http;
  http.setTimeout(1500);

  if (http.begin(client, buildFirebaseUrl("/rover/telemetry"))) {
    http.addHeader("Content-Type", "application/json");
    String body = "{\"state\":\"" + String(stateToString(roverState)) +
                  "\",\"mode\":\"AUTO\"" +
                  ",\"patrol\":" + String(patrolActive ? "true" : "false") +
                  ",\"distance_cm\":" + String(lastDistanceCm, 1) +
                  ",\"human_detected\":" + String(humanDetected ? "true" : "false") +
                  ",\"status\":\"online\"}";
    http.PATCH(body);
    http.end();
  }
}

// Firebase runs in its OWN FreeRTOS task on core 0.
// HTTPS/TLS calls take 0.5-2 s each; running them inside loop() froze the
// rover (no ultrasonic reads, no /event handling) which caused slow stops.
void firebaseTask(void* param) {
  unsigned long lastTelemetry = 0;
  for (;;) {
    if (firebaseEnabled()) {
      syncFromFirebase();
      if (millis() - lastTelemetry >= TELEMETRY_PUSH_MS) {
        lastTelemetry = millis();
        pushTelemetryToFirebase();
      }
    }
    vTaskDelay(pdMS_TO_TICKS(FIREBASE_SYNC_MS));
  }
}

// ===================== SERIAL BENCH TEST COMMANDS ===================
// Optional USB Serial Monitor shortcuts (115200 baud):
//   p = Pause / Resume autonomous patrol
//   h = Simulate human detected / cleared
//   t = Test servo sweep (Left -> Center -> Right -> Center)
//   c = Clear ERROR state
void handleSerialCommands() {
  if (!Serial.available()) return;
  char c = tolower(Serial.read());
  if (c == '\n' || c == '\r') return;

  switch (c) {
    case 'p':
      patrolActive = !patrolActive;
      if (!patrolActive) stopMotors();
      Serial.printf("Autonomous Patrol -> %s\n", patrolActive ? "ACTIVE" : "PAUSED");
      break;
    case 'h':
      humanDetected = !humanDetected;
      Serial.printf("Simulated humanDetected -> %s\n", humanDetected ? "true" : "false");
      break;
    case 'c':
      if (roverState == STATE_ERROR) {
        sensorFailCount = 0;
        enterState(STATE_PATROLLING, "error cleared");
      }
      break;
    case 't':
      stopMotors();
      Serial.println("Servo sweep test...");
      setServoAngle(SERVO_LEFT);   delay(450);
      setServoAngle(SERVO_CENTER); delay(350);
      setServoAngle(SERVO_RIGHT);  delay(450);
      setServoAngle(SERVO_CENTER);
      break;
  }
}

// ===================== NON-BLOCKING STATE HANDLERS ==================
void updateScanning(unsigned long now) {
  stopMotors();
  if (now - stateTimerMs < SCAN_SETTLE_MS) return;

  if (scanStep == SCAN_TO_LEFT) {
    distLeft = readDistanceCm();
    scanStep = SCAN_TO_CENTER;
    setServoAngle(SERVO_CENTER);
    stateTimerMs = now;
  } else if (scanStep == SCAN_TO_CENTER) {
    distCenter = readDistanceCm();
    scanStep = SCAN_TO_RIGHT;
    setServoAngle(SERVO_RIGHT);
    stateTimerMs = now;
  } else if (scanStep == SCAN_TO_RIGHT) {
    distRight = readDistanceCm();
    scanStep = SCAN_DECIDE;
    setServoAngle(SERVO_CENTER);
    stateTimerMs = now;
  } else if (scanStep == SCAN_DECIDE) {
    Serial.printf("[SCAN] L=%.1f cm | C=%.1f cm | R=%.1f cm\n", distLeft, distCenter, distRight);

    if (ULTRASONIC_ENABLED && distLeft < 0 && distCenter < 0 && distRight < 0) {
      enterState(STATE_ERROR, "Ultrasonic failed during scan");
      return;
    }

    bool leftClear   = distLeft   >= OBSTACLE_CM;
    bool centerClear = distCenter >= OBSTACLE_CM;
    bool rightClear  = distRight  >= OBSTACLE_CM;

    if (!leftClear && !centerClear && !rightClear) {
      avoidAction = AVOID_WAIT_RETRY;
      enterState(STATE_AVOIDING_OBSTACLE, "all blocked - waiting to rescan");
    } else if (centerClear && distCenter >= distLeft && distCenter >= distRight) {
      lastDistanceCm = distCenter; // Prevent stale <30cm reading from immediately re-triggering scan
      enterState(STATE_PATROLLING, "center clear");
    } else if (distLeft >= distRight) {
      avoidAction = AVOID_TURN_LEFT;
      enterState(STATE_AVOIDING_OBSTACLE, "turning left");
    } else {
      avoidAction = AVOID_TURN_RIGHT;
      enterState(STATE_AVOIDING_OBSTACLE, "turning right");
    }
  }
}

void updateAvoiding(unsigned long now) {
  if (avoidAction == AVOID_WAIT_RETRY) {
    stopMotors();
    if (now - stateTimerMs >= RETRY_SCAN_MS) {
      enterState(STATE_SCANNING, "retrying scan");
    }
    return;
  }

  if (avoidAction == AVOID_TURN_LEFT)  turnLeft();
  if (avoidAction == AVOID_TURN_RIGHT) turnRight();

  if (now - stateTimerMs >= TURN_DURATION_MS) {
    stopMotors();
    avoidAction = AVOID_NONE;
    enterState(STATE_PATROLLING, "turn complete");
  }
}

// ===================== SETUP & LOOP =================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Autonomous Security Rover [INITIALIZING] ===");

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);
  stopMotors();

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(LED_STATUS_PIN, OUTPUT);
  pinMode(LED_ALERT_PIN, OUTPUT);
  digitalWrite(LED_STATUS_PIN, LOW);
  digitalWrite(LED_ALERT_PIN, LOW);

  scanServo.setPeriodHertz(50);
  scanServo.attach(SERVO_PIN, 500, 2400);
  scanServo.write(SERVO_CENTER);
  servoAngle = SERVO_CENTER;

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
    delay(400);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nWiFi connected! Rover IP: http://");
    Serial.println(WiFi.localIP());
    digitalWrite(LED_STATUS_PIN, HIGH);
    setupLocalHttpServer();
    // Start Firebase in background on core 0 (Arduino loop runs on core 1)
    xTaskCreatePinnedToCore(firebaseTask, "firebase", 12288, NULL, 1, NULL, 0);
  } else {
    Serial.println("\nWiFi not connected (running autonomous patrol offline).");
  }

  Serial.println("Serial shortcuts: p=Pause/Resume | h=Human test | t=Servo test | c=Clear err");
  enterState(STATE_PATROLLING, "autonomous patrol started");
}

void loop() {
  unsigned long now = millis();

  handleSerialCommands();
  if (WiFi.status() == WL_CONNECTED) localServer.handleClient();

  // 1. Firebase now runs in background task (firebaseTask) - never blocks here

  // 2. Periodic ultrasonic reading (when not actively scanning)
  if (roverState != STATE_SCANNING && now - lastSensorReadMs >= SENSOR_INTERVAL_MS) {
    lastSensorReadMs = now;
    float d = readDistanceCm();
    if (d < 0) {
      sensorFailCount++;
      if (ULTRASONIC_ENABLED && sensorFailCount >= MAX_SENSOR_FAILURES) {
        enterState(STATE_ERROR, "Ultrasonic sensor stuck/fault");
      }
    } else {
      sensorFailCount = 0;
      lastDistanceCm = d;
    }
  }

  // Print live distance every 500ms in Serial Monitor for easy verification
  if (now - lastDistPrintMs >= 500) {
    lastDistPrintMs = now;
    Serial.printf("[DIST] %.1f cm | State: %s\n", lastDistanceCm, stateToString(roverState));
  }

  // 3. Human detection handling:
  //    - If STOP_ON_HUMAN == true: enter STATE_HUMAN_DETECTED and stop motors.
  //    - If STOP_ON_HUMAN == false: keep patrolling/avoiding obstacles while blinking alert LED.
  if (roverState != STATE_ERROR) {
    if (STOP_ON_HUMAN) {
      if (humanDetected && roverState != STATE_HUMAN_DETECTED) {
        enterState(STATE_HUMAN_DETECTED, "YOLO confirmed person");
      } else if (!humanDetected && roverState == STATE_HUMAN_DETECTED) {
        digitalWrite(LED_ALERT_PIN, LOW);
        enterState(STATE_PATROLLING, "human cleared - resuming patrol");
      }
    } else {
      if (humanDetected) {
        if (now - lastAlertBlinkMs >= 250) {
          lastAlertBlinkMs = now;
          alertLedState = !alertLedState;
          digitalWrite(LED_ALERT_PIN, alertLedState ? HIGH : LOW);
        }
      } else {
        digitalWrite(LED_ALERT_PIN, LOW);
      }
    }
  }

  // 4. Autonomous State Machine
  if (!patrolActive && roverState != STATE_ERROR) {
    stopMotors();
    return;
  }

  switch (roverState) {
    case STATE_PATROLLING:
      if (!humanDetected) digitalWrite(LED_ALERT_PIN, LOW);
      if (ULTRASONIC_ENABLED && lastDistanceCm > 0 && lastDistanceCm < OBSTACLE_CM) {
        enterState(STATE_SCANNING, "obstacle detected ahead");
      } else {
        moveForward();
      }
      break;

    case STATE_SCANNING:
      updateScanning(now);
      break;

    case STATE_AVOIDING_OBSTACLE:
      updateAvoiding(now);
      break;

    case STATE_HUMAN_DETECTED:
      stopMotors();
      if (now - lastAlertBlinkMs >= 250) {
        lastAlertBlinkMs = now;
        alertLedState = !alertLedState;
        digitalWrite(LED_ALERT_PIN, alertLedState ? HIGH : LOW);
      }
      break;

    case STATE_ERROR:
    case STATE_INITIALIZING:
    default:
      stopMotors();
      break;
  }
}
