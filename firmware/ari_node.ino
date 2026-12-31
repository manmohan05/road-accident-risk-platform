/*
 * Road Accident Risk Prediction Node - ESP32 DevKit V1
 * Author : Manmohan
 * Course : Embedded IoT Batch 01 (ABES_JAS26)
 *
 * Sensors : MPU6050 (IMU), NEO-6M (GPS), TFmini-S (LiDAR), YL-83 (rain), LDR (light)
 * Outputs : SSD1306 OLED HUD, piezo buzzer, relay-driven hazard LED strip, MQTT telemetry
 *
 * Axis convention (IMU fixed to the vehicle floor): X forward, Y left, Z up.
 * Core 1 (Arduino loop) : sensing, filtering, ARI, local alerts -> never waits on the network
 * Core 0 (netTask)      : Wi-Fi / MQTT only, fed through a FreeRTOS queue
 */
#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <MPU6050.h>
#include <TinyGPSPlus.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ------------------------------ user configuration ------------------------------
const char* WIFI_SSID   = "YOUR_SSID";
const char* WIFI_PASS   = "YOUR_PASSWORD";
const char* MQTT_HOST   = "broker.example.com";
const uint16_t MQTT_PORT = 1883;
const char* VEHICLE_ID  = "veh01";

// ------------------------------ pin map -----------------------------------------
#define PIN_SDA       21
#define PIN_SCL       22
#define PIN_GPS_RX    16   // ESP32 RX2 <- NEO-6M TX
#define PIN_GPS_TX    17
#define PIN_LIDAR_RX  26   // ESP32 RX1 <- TFmini-S TX
#define PIN_LIDAR_TX  27
#define PIN_RAIN_AO   34   // ADC1, input only
#define PIN_LDR       35   // ADC1, input only
#define PIN_BUZZER    25
#define PIN_RELAY     32
#define RELAY_ON      LOW  // opto-isolated relay boards are normally active-low
#define RELAY_OFF     HIGH

// ------------------------------ model constants ---------------------------------
const float GRAV           = 9.80665f;
const float MU_DRY         = 0.75f;    // dry asphalt, tyres in good condition
const float MU_WET_MIN     = 0.30f;    // standing water / oil film
const float RAIN_RAW_DRY   = 3900.0f;  // ADC counts, calibrate on the vehicle
const float RAIN_RAW_WET   = 1200.0f;
const float LDR_RAW_DARK   = 300.0f;
const float LDR_RAW_BRIGHT = 3000.0f;
const float SIGHT_BASE_M   = 120.0f;   // sight distance in clear daylight
const float TR_BASE        = 1.2f;     // driver reaction time, s

const float TTC_HI   = 4.0f, TTC_LO   = 1.5f;   // s
const float JERK_LO  = 2.0f, JERK_HI  = 8.0f;   // m/s^3
const float YAW_DEAD = 3.0f, YAW_TOL  = 10.0f;  // deg/s mismatch band
const float W_TTC  = 0.30f, W_SSD = 0.25f, W_FRIC = 0.20f;
const float W_JERK = 0.10f, W_YAW = 0.05f, W_ZONE = 0.10f;

const float ARI_ADV    = 35.0f, ARI_CAUT = 55.0f, ARI_CRIT = 75.0f;
const float TREND_RISE = 8.0f;         // fast-minus-slow EWMA, ARI points
const float LAMBDA_FAST = 0.30f, LAMBDA_SLOW = 0.05f;
const uint32_t HOLD_MS = 1500;         // minimum dwell before a stage steps down

const float ALPHA_ATT    = 0.995f;     // pitch complementary filter (tau ~ 2 s)
const float ALPHA_LPF    = 0.20f;      // 100 Hz first-order low-pass, fc ~ 4 Hz
const float K_GPS        = 0.60f;      // GPS correction gain on fused speed
const float VERT_SPIKE_G = 0.50f;      // pothole / speed-breaker gate
const uint32_t VERT_HOLD_MS = 300;

const float KF_Q = 9.0f;               // lead-vehicle acceleration variance, (m/s^2)^2
const float KF_R = 0.05f;              // range noise variance, m^2

struct Blackspot { double lat, lon; float radius; };
const Blackspot SPOTS[] = {            // replace with surveyed locations
  { 28.6700, 77.4500, 150.0f },
  { 28.6820, 77.4390, 200.0f }
};

const char* STAGE_TXT[4] = { "OK", "ADVISORY", "CAUTION", "CRITICAL" };

// ------------------------------ data types --------------------------------------
struct Telemetry {
  uint32_t ts;
  float ax, ay, yaw, speedKmh, headway, ttc, mu, vis, ari, trend;
  uint8_t stage;
  bool gpsOk, lidarOk, alertEvent;
  double lat, lon;
};

struct Dyn {                           // inputs to the risk model
  float ax_g, ay_g, yaw_dps, jerk, v, vrel, d, ttc, mu, vis, wet, zone;
  bool leadValid, speedOk;
};

struct RiskParts { float ttc, ssd, fric, jerk, yaw, zone; };

struct RangeKF {                       // 2-state Kalman filter: range and range rate
  float d = 0, r = 0, P00 = 1, P01 = 0, P10 = 0, P11 = 4;
  bool init = false;
  uint8_t rejects = 0;
};

// ------------------------------ globals -----------------------------------------
MPU6050 mpu;
TinyGPSPlus gps;
Adafruit_SSD1306 oled(128, 64, &Wire, -1);
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
QueueHandle_t telemQ;
RangeKF kf;

char TOPIC_TELEM[48], TOPIC_ALERT[48], TOPIC_STATUS[48];

float restAx = 0, restAy = 0, restAz = 1, gxBias = 0, gyBias = 0, gzBias = 0;
float pitch = 0, vEst = 0;
float axF = 0, ayF = 0, yawF = 0, axPrev = 0, jerkF = 0, axHold = 0, ayHold = 0;
float axHist[3] = {0, 0, 0}, ayHist[3] = {0, 0, 0};
float wetF = 0, visF = 1, ewmaFast = 0, ewmaSlow = 0;
float gpsSpeed = 0, headway = 99, closing = 0, ttc = 99;
bool gpsOk = false, speedOk = false, leadValid = false;
uint32_t lastGpsFix = 0, lastLidarMs = 0, suppressUntil = 0;
uint8_t stageNow = 0;

// ------------------------------ small helpers -----------------------------------
static inline float clamp01(float x) { return x < 0 ? 0 : (x > 1 ? 1 : x); }

static float med3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { b = c; }
  return (a > b) ? a : b;
}

static float readAdcAvg(int pin) {
  uint32_t s = 0;
  for (int i = 0; i < 8; i++) s += analogRead(pin);
  return s / 8.0f;
}

// ------------------------------ IMU ---------------------------------------------
void calibrateImu() {                  // vehicle stationary on level ground
  const int N = 500;
  double sx = 0, sy = 0, sz = 0, gx = 0, gy = 0, gz = 0;
  int16_t a1, a2, a3, g1, g2, g3;
  for (int i = 0; i < N; i++) {
    mpu.getMotion6(&a1, &a2, &a3, &g1, &g2, &g3);
    sx += a1; sy += a2; sz += a3; gx += g1; gy += g2; gz += g3;
    delay(5);
  }
  restAx = sx / N / 8192.0f; restAy = sy / N / 8192.0f; restAz = sz / N / 8192.0f;
  gxBias = gx / N / 65.5f;   gyBias = gy / N / 65.5f;   gzBias = gz / N / 65.5f;
}

// Reads one IMU sample, updates the filtered longitudinal/lateral acceleration,
// yaw rate and longitudinal jerk. Called every 10 ms.
void imuStep(float dt, uint32_t nowMs) {
  int16_t rax, ray, raz, rgx, rgy, rgz;
  mpu.getMotion6(&rax, &ray, &raz, &rgx, &rgy, &rgz);

  float axC = rax / 8192.0f - restAx;  // g, offset removed
  float ayC = ray / 8192.0f - restAy;
  float azC = raz / 8192.0f - restAz;
  float gyRad = (rgy / 65.5f - gyBias) * DEG_TO_RAD;
  float yawRate = rgz / 65.5f - gzBias; // deg/s, left turn positive

  // Pitch: gyro integration corrected by the gravity vector (removes road-grade bias).
  float pitchAcc = asinf(fmaxf(-0.5f, fminf(0.5f, axC)));
  pitch = ALPHA_ATT * (pitch - gyRad * dt) + (1.0f - ALPHA_ATT) * pitchAcc;
  float axLin = axC - sinf(pitch);     // linear longitudinal acceleration, g

  // Pothole / speed-breaker gate: a short vertical spike freezes the dynamic terms.
  if (fabsf(azC) > VERT_SPIKE_G) suppressUntil = nowMs + VERT_HOLD_MS;

  // Median-of-3 rejects single-sample impulses, then a first-order low-pass.
  axHist[2] = axHist[1]; axHist[1] = axHist[0]; axHist[0] = axLin;
  ayHist[2] = ayHist[1]; ayHist[1] = ayHist[0]; ayHist[0] = ayC;
  float axM = med3(axHist[0], axHist[1], axHist[2]);
  float ayM = med3(ayHist[0], ayHist[1], ayHist[2]);
  axF += ALPHA_LPF * (axM - axF);
  ayF += ALPHA_LPF * (ayM - ayF);
  yawF += ALPHA_LPF * (yawRate - yawF);

  float jerk = (axF - axPrev) * GRAV / dt; // m/s^3
  axPrev = axF;
  jerkF += 0.3f * (jerk - jerkF);

  if (nowMs >= suppressUntil) { axHold = axF; ayHold = ayF; }

  // Speed: dead-reckon with acceleration, pull towards GPS whenever a fresh fix arrives.
  vEst += axF * GRAV * dt;
  if (vEst < 0) vEst = 0;
  bool stationary = speedOk && gpsSpeed < 0.3f && fabsf(axF) < 0.03f;
  if (stationary) {                    // zero-velocity update + gyro re-zero
    vEst = 0;
    gzBias += 0.002f * (rgz / 65.5f - gzBias);
  }
}

// ------------------------------ GPS ---------------------------------------------
void gpsStep(uint32_t nowMs) {
  while (Serial2.available()) gps.encode(Serial2.read());
  gpsOk = gps.location.isValid() && gps.location.age() < 2000 &&
          gps.hdop.isValid() && gps.hdop.hdop() <= 4.0 && gps.satellites.value() >= 4;
  if (gpsOk && gps.speed.isUpdated()) {
    gpsSpeed = gps.speed.mps();
    if (lastGpsFix == 0) vEst = gpsSpeed;
    else vEst += K_GPS * (gpsSpeed - vEst);
    lastGpsFix = nowMs;
  }
  speedOk = (lastGpsFix != 0) && (nowMs - lastGpsFix < 5000); // dead-reckon for 5 s at most
}

float blackspotProximity() {
  if (!gpsOk) return 0;
  float best = 0;
  for (const Blackspot& s : SPOTS) {
    float dist = (float)TinyGPSPlus::distanceBetween(gps.location.lat(), gps.location.lng(),
                                                     s.lat, s.lon);
    float p = (dist <= s.radius) ? 1.0f : 1.0f - (dist - s.radius) / s.radius;
    best = fmaxf(best, clamp01(p));
  }
  return best;
}

// ------------------------------ LiDAR + Kalman range filter ---------------------
bool readLidar(uint16_t& distCm, uint16_t& strength) {
  static uint8_t buf[9];
  static uint8_t idx = 0;
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    if (idx == 0 && b != 0x59) continue;
    if (idx == 1 && b != 0x59) { idx = 0; continue; }
    buf[idx++] = b;
    if (idx == 9) {
      idx = 0;
      uint8_t sum = 0;
      for (int i = 0; i < 8; i++) sum += buf[i];
      if (sum == buf[8]) {
        distCm   = buf[2] | (buf[3] << 8);
        strength = buf[4] | (buf[5] << 8);
        return true;
      }
    }
  }
  return false;
}

void kfUpdate(RangeKF& k, float z, float dt) {
  if (!k.init) { k.d = z; k.r = 0; k.P00 = 1; k.P01 = k.P10 = 0; k.P11 = 4; k.init = true; return; }
  k.d += k.r * dt;                     // predict (constant velocity)
  float dt2 = dt * dt;
  float p00 = k.P00 + dt * (k.P10 + k.P01) + dt2 * k.P11 + KF_Q * dt2 * dt2 / 4.0f;
  float p01 = k.P01 + dt * k.P11 + KF_Q * dt2 * dt / 2.0f;
  float p10 = k.P10 + dt * k.P11 + KF_Q * dt2 * dt / 2.0f;
  float p11 = k.P11 + KF_Q * dt2;

  float S = p00 + KF_R, y = z - k.d;
  if (fabsf(y) > 3.0f * sqrtf(S) && k.rejects < 5) { // innovation gate
    k.rejects++;
    k.P00 = p00; k.P01 = p01; k.P10 = p10; k.P11 = p11;
    return;
  }
  if (k.rejects >= 5) { k.init = false; k.rejects = 0; kfUpdate(k, z, dt); return; } // cut-in
  k.rejects = 0;
  float k0 = p00 / S, k1 = p10 / S;
  k.d += k0 * y;
  k.r += k1 * y;
  k.P00 = (1 - k0) * p00; k.P01 = (1 - k0) * p01;
  k.P10 = p10 - k1 * p00; k.P11 = p11 - k1 * p01;
}

void lidarStep(uint32_t nowMs) {
  static uint32_t lastUs = 0;
  uint16_t dCm, str;
  while (readLidar(dCm, str)) {
    uint32_t us = micros();
    float dt = (lastUs == 0) ? 0.01f : (us - lastUs) * 1e-6f;
    lastUs = us;
    if (str < 100 || str == 0xFFFF || dCm < 10 || dCm > 1200) continue; // weak or saturated
    kfUpdate(kf, dCm / 100.0f, fmaxf(dt, 0.002f));
    lastLidarMs = nowMs;
  }
  leadValid = kf.init && (nowMs - lastLidarMs < 300);
  if (!leadValid) { kf.init = false; headway = 99; closing = 0; ttc = 99; return; }
  headway = kf.d;
  closing = -kf.r;                     // positive when the gap is shrinking
  ttc = (closing > 0.5f) ? headway / closing : 99.0f;
}

// ------------------------------ environment -------------------------------------
void envStep() {
  float wet = clamp01((RAIN_RAW_DRY - readAdcAvg(PIN_RAIN_AO)) / (RAIN_RAW_DRY - RAIN_RAW_WET));
  float vis = clamp01((readAdcAvg(PIN_LDR) - LDR_RAW_DARK) / (LDR_RAW_BRIGHT - LDR_RAW_DARK));
  wetF += 0.10f * (wet - wetF);
  visF += 0.10f * (vis - visF);
}

// ------------------------------ risk model --------------------------------------
float computeARI(const Dyn& s, RiskParts& p) {
  // 1. Time-to-collision
  p.ttc = clamp01((TTC_HI - s.ttc) / (TTC_HI - TTC_LO));

  // 2. Stopping-distance ratio with wet-road friction
  float tr = TR_BASE + 0.5f * (1.0f - s.vis);
  float need, avail;
  if (s.leadValid) {                   // reaction travel + closing-speed braking
    float vr = fmaxf(s.vrel, 0.0f);
    need = s.v * tr + vr * vr / (2.0f * s.mu * GRAV);
    avail = s.d;
  } else {                             // full stopping distance vs. sight distance
    need = s.v * tr + s.v * s.v / (2.0f * s.mu * GRAV);
    avail = SIGHT_BASE_M * (0.4f + 0.6f * s.vis) * (1.0f - 0.3f * s.wet);
  }
  p.ssd = clamp01((need / fmaxf(avail, 1.0f) - 0.5f) / 0.5f);

  // 3. Friction-circle utilisation
  float U = sqrtf(s.ax_g * s.ax_g + s.ay_g * s.ay_g) / s.mu;
  p.fric = clamp01((U - 0.4f) / 0.5f);

  // 4. Longitudinal jerk
  p.jerk = clamp01((fabsf(s.jerk) - JERK_LO) / (JERK_HI - JERK_LO));

  // 5. Yaw-rate consistency: measured yaw rate vs. a_y / v expected from the path
  p.yaw = 0;
  if (s.speedOk && s.v > 5.0f) {
    float yawExp = (s.ay_g * GRAV / s.v) * RAD_TO_DEG;
    p.yaw = clamp01((fabsf(s.yaw_dps - yawExp) - YAW_DEAD) / (YAW_TOL - YAW_DEAD));
  }

  // 6. Blackspot proximity, weighted by speed
  p.zone = s.zone * clamp01(s.v / 15.0f);

  float ari = 100.0f * (W_TTC * p.ttc + W_SSD * p.ssd + W_FRIC * p.fric +
                        W_JERK * p.jerk + W_YAW * p.yaw + W_ZONE * p.zone);
  if (p.ttc >= 1.0f || p.fric >= 1.0f) ari = fmaxf(ari, 80.0f); // critical override
  return ari;
}

// Staged warning with escalation persistence and step-down dwell time.
uint8_t updateStage(float ariRaw, float fast, float trend, uint32_t nowMs, bool& changed) {
  static uint8_t stage = 0, escTicks = 0;
  static uint32_t holdStart = 0;
  uint8_t target = 0;
  if (ariRaw >= ARI_CRIT) target = 3;
  else if (fast >= ARI_CAUT || (fast >= 40.0f && trend >= TREND_RISE)) target = 2;
  else if (fast >= ARI_ADV) target = 1;

  changed = false;
  if (target > stage) {
    escTicks++;
    if (target == 3 || escTicks >= 2) {
      stage = target; escTicks = 0; holdStart = nowMs; changed = true;
    }
  } else if (target == stage) {
    escTicks = 0; holdStart = nowMs;
  } else {
    escTicks = 0;
    if (nowMs - holdStart > HOLD_MS) { stage--; holdStart = nowMs; changed = true; }
  }
  return stage;
}

// ------------------------------ local actuators ---------------------------------
void driveActuators(uint8_t stage, uint32_t now) {
  bool buzz = false, led = false;
  switch (stage) {
    case 1: buzz = (now % 4000) < 80; break;                                   // chirp every 4 s
    case 2: buzz = (now % 1000) < 150; led = (now % 1000) < 500; break;        // 1 Hz
    case 3: buzz = (now % 300)  < 200; led = (now % 500)  < 250; break;        // urgent
  }
  digitalWrite(PIN_BUZZER, buzz ? HIGH : LOW);
  digitalWrite(PIN_RELAY,  led  ? RELAY_ON : RELAY_OFF);
}

void drawHud(const Telemetry& t) {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(2);
  oled.setCursor(0, 0);
  oled.printf("%3.0f", t.speedKmh);
  oled.setTextSize(1);
  oled.print(" km/h");
  oled.setCursor(0, 20);
  oled.printf("ARI %3.0f %s", t.ari, STAGE_TXT[t.stage]);
  oled.drawRect(0, 32, 128, 8, SSD1306_WHITE);
  oled.fillRect(0, 32, (int)(1.28f * fminf(t.ari, 100.0f)), 8, SSD1306_WHITE);
  oled.setCursor(0, 44);
  oled.printf("TTC %4.1fs D %4.1fm", fminf(t.ttc, 99.9f), t.headway);
  oled.setCursor(0, 54);
  oled.printf("mu %.2f vis %.0f%% %s", t.mu, t.vis * 100.0f, t.gpsOk ? "GPS" : "noGPS");
  oled.display();
}

// ------------------------------ MQTT task (core 0) ------------------------------
void mqttConnect() {
  static uint32_t lastTry = 0;
  if (millis() - lastTry < 3000) return;
  lastTry = millis();
  String cid = String("ari-") + VEHICLE_ID;
  if (mqtt.connect(cid.c_str(), nullptr, nullptr, TOPIC_STATUS, 0, true, "offline")) {
    mqtt.publish(TOPIC_STATUS, "online", true);
  }
}

void publishTelemetry(const Telemetry& t) {
  static uint32_t lastAlertPub = 0;
  char buf[384];
  snprintf(buf, sizeof(buf),
    "{\"t\":%lu,\"v\":%.1f,\"ax\":%.3f,\"ay\":%.3f,\"yaw\":%.1f,\"d\":%.2f,\"ttc\":%.1f,"
    "\"mu\":%.2f,\"vis\":%.2f,\"ari\":%.1f,\"trend\":%.1f,\"stage\":%u,"
    "\"gps\":%u,\"lidar\":%u,\"lat\":%.6f,\"lon\":%.6f}",
    (unsigned long)t.ts, t.speedKmh, t.ax, t.ay, t.yaw, t.headway, fminf(t.ttc, 99.9f),
    t.mu, t.vis, t.ari, t.trend, (unsigned)t.stage, (unsigned)t.gpsOk, (unsigned)t.lidarOk,
    t.lat, t.lon);
  mqtt.publish(TOPIC_TELEM, buf);

  // PubSubClient publishes at QoS 0, so a stage change is sent at once and then repeated at 1 Hz.
  bool repeat = (t.stage >= 2) && (t.ts - lastAlertPub > 1000);
  if (t.alertEvent || repeat) {
    char ab[96];
    snprintf(ab, sizeof(ab), "{\"t\":%lu,\"stage\":%u,\"ari\":%.1f,\"ttc\":%.1f}",
             (unsigned long)t.ts, (unsigned)t.stage, t.ari, fminf(t.ttc, 99.9f));
    mqtt.publish(TOPIC_ALERT, ab);
    lastAlertPub = t.ts;
  }
}

void netTask(void*) {
  Telemetry t;
  uint32_t lastWifi = 0;
  for (;;) {
    if (WiFi.status() != WL_CONNECTED) {
      if (millis() - lastWifi > 5000) {
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASS);
        lastWifi = millis();
      }
      xQueueReset(telemQ);             // drop stale samples while offline
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    if (!mqtt.connected()) mqttConnect();
    mqtt.loop();
    if (xQueueReceive(telemQ, &t, pdMS_TO_TICKS(20)) == pdTRUE && mqtt.connected()) {
      publishTelemetry(t);
    }
  }
}

// ------------------------------ setup / loop ------------------------------------
void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, RELAY_OFF);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_RAIN_AO, ADC_11db);
  analogSetPinAttenuation(PIN_LDR, ADC_11db);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  oled.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  mpu.initialize();
  if (!mpu.testConnection()) Serial.println("MPU6050 not responding");
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_4);    // 8192 LSB/g
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_500);    // 65.5 LSB/(deg/s)
  mpu.setDLPFMode(MPU6050_DLPF_BW_42);               // hardware low-pass, ~42 Hz
  calibrateImu();

  Serial2.setRxBufferSize(1024);
  Serial2.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  Serial1.begin(115200, SERIAL_8N1, PIN_LIDAR_RX, PIN_LIDAR_TX);

  snprintf(TOPIC_TELEM,  sizeof(TOPIC_TELEM),  "ari/%s/telemetry", VEHICLE_ID);
  snprintf(TOPIC_ALERT,  sizeof(TOPIC_ALERT),  "ari/%s/alert",     VEHICLE_ID);
  snprintf(TOPIC_STATUS, sizeof(TOPIC_STATUS), "ari/%s/status",    VEHICLE_ID);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setBufferSize(512);
  mqtt.setSocketTimeout(2);
  mqtt.setKeepAlive(15);

  telemQ = xQueueCreate(8, sizeof(Telemetry));
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
  static uint32_t tImuUs = 0, tAri = 0, tEnv = 0, tTelem = 0, tHud = 0;
  static float ariRaw = 0, trend = 0;
  static RiskParts parts;
  static Telemetry tel;
  uint32_t nowMs = millis();

  gpsStep(nowMs);
  lidarStep(nowMs);

  uint32_t nowUs = micros();
  if (nowUs - tImuUs >= 10000) {       // 100 Hz inertial loop
    float dt = (tImuUs == 0) ? 0.01f : (nowUs - tImuUs) * 1e-6f;
    tImuUs = nowUs;
    imuStep(dt, nowMs);
  }

  if (nowMs - tEnv >= 100) { tEnv = nowMs; envStep(); } // 10 Hz environment

  if (nowMs - tAri >= 50) {            // 20 Hz risk model
    tAri = nowMs;
    bool frozen = nowMs < suppressUntil;
    Dyn s;
    s.ax_g = frozen ? axHold : axF;
    s.ay_g = frozen ? ayHold : ayF;
    s.yaw_dps = yawF;
    s.jerk = frozen ? 0.0f : jerkF;
    s.v = speedOk ? vEst : 0.0f;
    s.vrel = closing; s.d = headway; s.ttc = ttc;
    s.mu = MU_DRY - (MU_DRY - MU_WET_MIN) * wetF;
    s.vis = visF; s.wet = wetF;
    s.zone = blackspotProximity();
    s.leadValid = leadValid; s.speedOk = speedOk;

    ariRaw = computeARI(s, parts);
    ewmaFast += LAMBDA_FAST * (ariRaw - ewmaFast);
    ewmaSlow += LAMBDA_SLOW * (ariRaw - ewmaSlow);
    trend = ewmaFast - ewmaSlow;

    bool changed;
    stageNow = updateStage(ariRaw, ewmaFast, trend, nowMs, changed);

    tel.ts = nowMs; tel.ax = s.ax_g; tel.ay = s.ay_g; tel.yaw = s.yaw_dps;
    tel.speedKmh = s.v * 3.6f; tel.headway = headway; tel.ttc = ttc;
    tel.mu = s.mu; tel.vis = s.vis; tel.ari = ariRaw; tel.trend = trend;
    tel.stage = stageNow; tel.gpsOk = gpsOk; tel.lidarOk = leadValid;
    tel.lat = gpsOk ? gps.location.lat() : 0.0;
    tel.lon = gpsOk ? gps.location.lng() : 0.0;
    if (changed) {                     // stage change goes out at once
      tel.alertEvent = true;
      xQueueSend(telemQ, &tel, 0);
      tel.alertEvent = false;
    }
  }

  driveActuators(stageNow, nowMs);     // local alert never waits on Wi-Fi

  if (nowMs - tTelem >= 200) {         // 5 Hz telemetry
    tTelem = nowMs;
    xQueueSend(telemQ, &tel, 0);
  }
  if (nowMs - tHud >= 250) { tHud = nowMs; drawHud(tel); } // 4 Hz HUD
}
