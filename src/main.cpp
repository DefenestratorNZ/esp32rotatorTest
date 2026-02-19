#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <LSM303.h>   // Pololu LSM303 library

/************ WiFi Config ************/
static const char* WIFI_SSID = "YOUR_SSID";
static const char* WIFI_PASS = "YOUR_PASSWORD";

/************ Pin Mapping (ESP32-S3-USB-OTG / esp32s3usbotg) ************/
/*
  Based on ESP32-S3-USB-OTG User Guide pin table:
  - FREE pins: GPIO45, GPIO46, GPIO48, GPIO26, GPIO47, GPIO3
  - LEDs: GPIO15 (green), GPIO16 (yellow)
  - Buttons: GPIO14 (MENU), GPIO10 (UP), GPIO11 (DW), GPIO0 (OK) etc.
  - USB: GPIO18 (USB_SEL), GPIO19 (D-), GPIO20 (D+)
  Source: Espressif user guide pin layout. [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)
*/

// I2C for LSM303DLHC (use FREE pins)
static const int PIN_I2C_SDA = 26;  // FREE_4 [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)
static const int PIN_I2C_SCL = 47;  // FREE_5 [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)

// --- L298N Azimuth motor (Motor A) ---
static const int PIN_AZ_IN1 = 45;   // FREE_1 [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)
static const int PIN_AZ_IN2 = 46;   // FREE_2 [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)
static const int PIN_AZ_EN  = 15;   // LED_GREEN (PWM ok, LED will vary) [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)

// --- L298N Elevation motor (Motor B) ---
static const int PIN_EL_IN3 = 16;   // LED_YELLOW [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)
static const int PIN_EL_IN4 = 3;    // FREE_6 [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)
static const int PIN_EL_EN  = 14;   // BUTTON_MENU (PWM ok; avoid pressing MENU) [1](https://www.qsl.net/yo4tnv/HamSoftware/SAT/rotator.pdf)

/************ Motion Limits & Tuning ************/
static const float EL_MIN_DEG = -10.0f;
static const float EL_MAX_DEG = 190.0f;

// control loop
static const uint32_t CONTROL_PERIOD_MS = 20; // 50 Hz

// deadband (stop when close enough)
static const float AZ_DEADBAND = 2.0f;  // degrees
static const float EL_DEADBAND = 2.0f;  // degrees

// proportional gains (start conservative)
static const float KP_AZ = 3.0f;   // PWM per degree error
static const float KP_EL = 3.0f;

// PWM limits
static const int PWM_MIN = 90;     // overcome stiction
static const int PWM_MAX = 255;

// filtering (0..1). Lower = smoother/slower.
static const float LPF_ALPHA = 0.15f;

// magnetic declination (set 0 if unsure)
static const float MAG_DECLINATION_DEG = 0.0f;

// sensor mounting offsets (calibrate)
static float azOffsetDeg = 0.0f;
static float elOffsetDeg = 0.0f;

/************ EasyComm State ************/
WebServer server(80);
LSM303 compass;

static volatile float targetAzDeg = 0.0f;   // 0..360
static volatile float targetElDeg = 0.0f;   // -10..190 (soft limited)

// manual jog mode
enum class ControlMode { POSITION, MANUAL };
static volatile ControlMode mode = ControlMode::POSITION;
static volatile int manualAz = 0; // -1 left, +1 right, 0 stop
static volatile int manualEl = 0; // -1 down, +1 up,    0 stop
static volatile uint32_t manualTimeoutMs = 0;
static const uint32_t MANUAL_HOLD_MS = 600; // if no further manual cmds, revert

/************ Measured Angles ************/
static float azMeasDeg = 0.0f;   // filtered
static float elMeasDeg = 0.0f;   // filtered

/************ Helpers ************/
static float wrap360(float d) {
  while (d < 0) d += 360.0f;
  while (d >= 360.0f) d -= 360.0f;
  return d;
}

// shortest signed angle error from current->target in degrees, range [-180, +180]
static float angleErrorDeg(float target, float current) {
  float e = wrap360(target) - wrap360(current);
  if (e > 180.0f) e -= 360.0f;
  if (e < -180.0f) e += 360.0f;
  return e;
}

static float clampf(float v, float lo, float hi) {
  return (v < lo) ? lo : (v > hi) ? hi : v;
}

static void motorStopAz() {
  digitalWrite(PIN_AZ_IN1, LOW);
  digitalWrite(PIN_AZ_IN2, LOW);
  ledcWrite(0, 0);
}
static void motorStopEl() {
  digitalWrite(PIN_EL_IN3, LOW);
  digitalWrite(PIN_EL_IN4, LOW);
  ledcWrite(1, 0);
}

static void motorDriveAz(int dir, int pwm) {
  pwm = constrain(pwm, 0, 255);
  if (dir > 0) {          // right
    digitalWrite(PIN_AZ_IN1, HIGH);
    digitalWrite(PIN_AZ_IN2, LOW);
  } else if (dir < 0) {   // left
    digitalWrite(PIN_AZ_IN1, LOW);
    digitalWrite(PIN_AZ_IN2, HIGH);
  } else {
    motorStopAz();
    return;
  }
  ledcWrite(0, pwm);
}

static void motorDriveEl(int dir, int pwm) {
  pwm = constrain(pwm, 0, 255);
  if (dir > 0) {          // up
    digitalWrite(PIN_EL_IN3, HIGH);
    digitalWrite(PIN_EL_IN4, LOW);
  } else if (dir < 0) {   // down
    digitalWrite(PIN_EL_IN3, LOW);
    digitalWrite(PIN_EL_IN4, HIGH);
  } else {
    motorStopEl();
    return;
  }
  ledcWrite(1, pwm);
}

/************ Sensor Processing ************/
static void readOrientation(float &azDegOut, float &elDegOut) {
  compass.read();

  float ax = (float)compass.a.x;
  float ay = (float)compass.a.y;
  float az = (float)compass.a.z;

  float mx = (float)compass.m.x;
  float my = (float)compass.m.y;
  float mz = (float)compass.m.z;

  // roll/pitch from accel
  float roll  = atan2f(ay, az);
  float pitch = atan2f(-ax, sqrtf(ay*ay + az*az));

  // tilt-compensated mag
  float Xh = mx * cosf(pitch) + mz * sinf(pitch);
  float Yh = mx * sinf(roll) * sinf(pitch) + my * cosf(roll) - mz * sinf(roll) * cosf(pitch);

  float heading = atan2f(Yh, Xh) * 180.0f / PI;
  heading += MAG_DECLINATION_DEG;
  heading = wrap360(heading + azOffsetDeg);

  // elevation: mount-dependent axis choice!
  float elev = atan2f(-ax, az) * 180.0f / PI;
  elev += elOffsetDeg;
  while (elev > 180.0f) elev -= 360.0f;
  while (elev < -180.0f) elev += 360.0f;

  azDegOut = heading;
  elDegOut = elev;
}

/************ EasyComm Parsing ************/
static void applyEasyCommToken(const String &tok) {
  if (tok.length() < 2) return;
  String cmd = tok.substring(0, 2);
  String val = tok.substring(2);

  cmd.toUpperCase();

  if (cmd == "AZ") {
    float az = val.toFloat();
    targetAzDeg = wrap360(az);
    mode = ControlMode::POSITION;
  } else if (cmd == "EL") {
    float el = val.toFloat();
    targetElDeg = clampf(el, EL_MIN_DEG, EL_MAX_DEG);
    mode = ControlMode::POSITION;
  } else if (cmd == "ML") {
    manualAz = -1; mode = ControlMode::MANUAL; manualTimeoutMs = millis() + MANUAL_HOLD_MS;
  } else if (cmd == "MR") {
    manualAz = +1; mode = ControlMode::MANUAL; manualTimeoutMs = millis() + MANUAL_HOLD_MS;
  } else if (cmd == "MU") {
    manualEl = +1; mode = ControlMode::MANUAL; manualTimeoutMs = millis() + MANUAL_HOLD_MS;
  } else if (cmd == "MD") {
    manualEl = -1; mode = ControlMode::MANUAL; manualTimeoutMs = millis() + MANUAL_HOLD_MS;
  } else if (cmd == "SA") {
    manualAz = 0; motorStopAz();
  } else if (cmd == "SE") {
    manualEl = 0; motorStopEl();
  } else if (cmd == "VE") {
    // handled in /ve endpoint
  }
}

static void parseEasyCommLine(const String &line) {
  int start = 0;
  while (start < (int)line.length()) {
    while (start < (int)line.length() && isspace((unsigned char)line[start])) start++;
    if (start >= (int)line.length()) break;
    int end = start;
    while (end < (int)line.length() && !isspace((unsigned char)line[end])) end++;
    String tok = line.substring(start, end);
    applyEasyCommToken(tok);
    start = end;
  }
}

/************ HTTP Handlers ************/
static void handleRoot() {
  String msg =
    "ESP32-S3 EasyCommII Rotator (esp32s3usbotg)\n\n"
    "GET  /easycomm?cmd=AZ123.4%20EL45.6\n"
    "POST /easycomm   body: 'AZ123.4 EL45.6'\n"
    "GET  /status\n"
    "GET  /ve\n";
  server.send(200, "text/plain", msg);
}

static void handleEasyComm() {
  String cmd;
  if (server.method() == HTTP_GET) {
    cmd = server.arg("cmd");
  } else {
    cmd = server.arg("plain");
  }

  if (cmd.length() == 0) {
    server.send(400, "text/plain", "Missing cmd");
    return;
  }

  parseEasyCommLine(cmd);

  String reply = "AZ" + String(azMeasDeg, 1) + " EL" + String(elMeasDeg, 1);
  server.send(200, "text/plain", reply);
}

static void handleStatus() {
  String reply =
    "AZ" + String(azMeasDeg, 1) + " EL" + String(elMeasDeg, 1) +
    "\nTAZ" + String(targetAzDeg, 1) + " TEL" + String(targetElDeg, 1);
  server.send(200, "text/plain", reply);
}

static void handleVE() {
  server.send(200, "text/plain", "VEESP32S3-USB-OTG-TRACKER-1.0");
}

/************ Setup/Loop ************/
void setup() {
  Serial.begin(115200);

  // Motor pins
  pinMode(PIN_AZ_IN1, OUTPUT);
  pinMode(PIN_AZ_IN2, OUTPUT);
  pinMode(PIN_EL_IN3, OUTPUT);
  pinMode(PIN_EL_IN4, OUTPUT);

  // PWM channels (ESP32 LEDC)
  ledcSetup(0, 20000, 8);
  ledcAttachPin(PIN_AZ_EN, 0);

  ledcSetup(1, 20000, 8);
  ledcAttachPin(PIN_EL_EN, 1);

  motorStopAz();
  motorStopEl();

  // I2C + sensor init
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  if (!compass.init()) {
    Serial.println("LSM303 init failed");
  }
  compass.enableDefault();

  // WiFi STA
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("WiFi connecting");
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected: ");
  Serial.println(WiFi.localIP());

  // HTTP routes
  server.on("/", handleRoot);
  server.on("/easycomm", HTTP_GET, handleEasyComm);
  server.on("/easycomm", HTTP_POST, handleEasyComm);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/ve", HTTP_GET, handleVE);

  server.begin();

  targetAzDeg = 0.0f;
  targetElDeg = 0.0f;
}

void loop() {
  server.handleClient();

  static uint32_t lastControl = 0;
  uint32_t now = millis();
  if (now - lastControl < CONTROL_PERIOD_MS) return;
  lastControl = now;

  float azRaw, elRaw;
  readOrientation(azRaw, elRaw);

  // low-pass filter
  azMeasDeg = wrap360(azMeasDeg + LPF_ALPHA * angleErrorDeg(azRaw, azMeasDeg));
  elMeasDeg = elMeasDeg + LPF_ALPHA * (elRaw - elMeasDeg);

  // manual timeout
  if (mode == ControlMode::MANUAL && (int32_t)(now - manualTimeoutMs) > 0) {
    manualAz = 0;
    manualEl = 0;
    mode = ControlMode::POSITION;
  }

  // elevation hard safety stop if outside soft range
  if (elMeasDeg < EL_MIN_DEG - 2.0f || elMeasDeg > EL_MAX_DEG + 2.0f) {
    motorStopEl();
  }

  if (mode == ControlMode::MANUAL) {
    int jogPwm = 150;

    if (manualAz == 0) motorStopAz();
    else motorDriveAz(manualAz, jogPwm);

    if (manualEl == 0) motorStopEl();
    else {
      if ((manualEl > 0 && elMeasDeg >= EL_MAX_DEG) || (manualEl < 0 && elMeasDeg <= EL_MIN_DEG)) {
        motorStopEl();
      } else {
        motorDriveEl(manualEl, jogPwm);
      }
    }
    return;
  }

  // POSITION control
  float eAz = angleErrorDeg(targetAzDeg, azMeasDeg);
  float eEl = (targetElDeg - elMeasDeg);

  // AZ control
  if (fabsf(eAz) <= AZ_DEADBAND) {
    motorStopAz();
  } else {
    int dir = (eAz > 0) ? +1 : -1;
    int pwm = (int)roundf(fabsf(eAz) * KP_AZ);
    pwm = constrain(pwm, PWM_MIN, PWM_MAX);
    motorDriveAz(dir, pwm);
  }

  // EL control
  if (fabsf(eEl) <= EL_DEADBAND) {
    motorStopEl();
  } else {
    int dir = (eEl > 0) ? +1 : -1;
    if ((dir > 0 && elMeasDeg >= EL_MAX_DEG) || (dir < 0 && elMeasDeg <= EL_MIN_DEG)) {
      motorStopEl();
    } else {
      int pwm = (int)roundf(fabsf(eEl) * KP_EL);
      pwm = constrain(pwm, PWM_MIN, PWM_MAX);
      motorDriveEl(dir, pwm);
    }
  }
}