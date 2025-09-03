#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <TinyGPS++.h>
#include <math.h>

// ---- Speed alert (buzzer) ----
const int   BUZZER_PIN = 5;        // set to your buzzer pin (or reuse VIBRATOR_MOTOR_PIN)
const float SPEED_ALERT_KMPH = 80; // threshold speed in km/h


// ================ MQ-3 =======================
// ----- pins -----
const int PIN_DO  = 27;      // MQ-3 DO -> GPIO27 (any digital pin)
const int PIN_AO  = 34;      // MQ-3 AO -> GPIO34 (ADC pin), optional
const int PIN_LED = 2;       // On-board LED (often GPIO2 on ESP32)
const bool LED_ACTIVE_HIGH = true;  // not used below but kept for clarity

unsigned long sirenOffAt = 0; // Siren cooldown timer
bool sirenActive = false;     // Siren state

// Function to play police siren effect
void playSiren() {
  const int duration = 400; // 400 ms per tone
  const int cycles = 6;     // 6 cycles (high + low) = ~4.8 seconds

  for (int i = 0; i < cycles; i++) {
    tone(BUZZER_PIN, 1200); // High pitch (1200 Hz)
    delay(duration);
    tone(BUZZER_PIN, 800);  // Low pitch (800 Hz)
    delay(duration);
  }
  noTone(BUZZER_PIN); // Stop buzzer
}






// ================ Ultrasonic w/ Vibrator motor ==============
// --- Pin Definitions ---
const int US016_OUT_PIN = 32;    // US-016 Analog Output
const int US016_RANGE_PIN = 18;  // US-016 Range Selection (e.g., for 3m)
const int VIBRATOR_MOTOR_PIN = 4; // Digital pin for vibrator motor

// --- Distance Thresholds (in cm) ---
const float VIBRATE_DISTANCE_MIN = 50.0;
const float VIBRATE_DISTANCE_MAX = 70.0;
const float PREVIOUS_DISTANCE_THRESHOLD = 80.0;

// --- Sensor Calibration ---
const float ADC_MAX_VALUE = 4095.0;
const float MAX_RANGE_3M_MM = 3000.0; // 3 meters = 300 cm
float currentMaxRangeMM = MAX_RANGE_3M_MM;

// --- State Variable ---
float previousDistanceCM = 0.0;

// Vibrator non-blocking state
bool vibActive = false;
unsigned long vibOffAt = 0;

// ================ GPS ==================
#define RXD2 16
#define TXD2 17
#define GPS_BAUD 9600

TinyGPSPlus gps;
HardwareSerial gpsSerial(2);

// ===== AP config =====
const char* AP_SSID = "ESP32_AP";
const char* AP_PASS = "12345678";  // >= 8 chars
IPAddress apIP(192,168,4,1);
IPAddress apGW(192,168,4,1);
IPAddress apMASK(255,255,255,0);

// ===== Phone server config =====
const char* PHONE_IP   = "192.168.4.2";   // hardcoded phone IP
const uint16_t PHONE_PORT = 8080;
const char* SMS_PATH  = "/sms";

const char* TO_NUMBER = "+8801611706462";

// ---------- HTTP JSON SMS ----------
bool postSMS(const String& to, const String& msg) {
  HTTPClient http;
  String url = String("http://") + PHONE_IP + ":" + String(PHONE_PORT) + SMS_PATH;
  if (!http.begin(url)) {
    Serial.println("HTTP begin failed");
    return false;
  }
  http.addHeader("Content-Type", "application/json");

  auto escapeJson = [](const String& s){
    String out; out.reserve(s.length()+8);
    for (size_t i=0;i<s.length();++i){
      char c = s[i];
      if (c=='"' || c=='\\') { out += '\\'; out += c; }
      else if (c=='\n') out += "\\n";
      else out += c;
    }
    return out;
  };

  String body = String("{\"to\":\"") + to + "\",\"msg\":\"" + escapeJson(msg) + "\"}";
  Serial.println("POST " + url);
  Serial.println("BODY " + body);

  int code = http.POST(body);
  Serial.printf("HTTP code: %d\n", code);
  if (code > 0) {
    Serial.println(http.getString());
  }
  http.end();
  return code == 200;
}

// Helper: build crash SMS text including GPS (if available)
String buildCrashSMS() {
  String msg = "CRASH ALERT!";
  if (gps.location.isValid()) {
    double lat = gps.location.lat();
    double lon = gps.location.lng();
    msg += " Location: ";
    msg += String(lat, 6); msg += ", ";
    msg += String(lon, 6);
    if (gps.speed.isValid()) {
      msg += "  Speed: ";
      msg += String(gps.speed.kmph(), 1);
      msg += " km/h";
    }
    msg += "  Map: http://maps.google.com/?q=";
    msg += String(lat, 6); msg += ",";
    msg += String(lon, 6);
  } else {
    msg += "No GPS location found";
  }
  return msg;
}

// ---------- MPU6050-Hardware ----------
Adafruit_MPU6050 mpu;
const int LED_PIN = 2;            // onboard LED (also PIN_LED)

// ---------- Sample timing ----------
const float LOOP_HZ = 200.0f;     // target IMU update rate
const float DT = 1.0f / LOOP_HZ;  // 5 ms

// ---------- Calibration ----------
const int CALIB_SAMPLES = 600;    // ≈3s at 200 Hz
float ax_bias=0, ay_bias=0, az_bias=0;
float gx_bias=0, gy_bias=0, gz_bias=0;

// ---------- Thresholds ----------
float IMPACT_G_MAG     = 3.2f;
float GYRO_SPIKE_DPS   = 250.0f;
float ORIENT_DELTA_DEG = 45.0f;
unsigned long ORIENT_WINDOW_MS = 1200;
float GYRO_STILL_DPS   = 15.0f;
float ACC_VAR_STILL    = 0.015f;
unsigned long STILL_TIME_MS    = 3000;
unsigned long COOLDOWN_MS      = 7000;

// ---------- State machine ----------
enum CrashState { NORMAL, IMPACT, ORIENT_CHECK, STILL_CHECK, COOLDOWN };
CrashState state = NORMAL;

unsigned long t_impact = 0;
float pitch_at_impact = 0.0f, roll_at_impact = 0.0f;
unsigned long t_still_start = 0;
unsigned long t_cooldown_start = 0;

// ---------- Runtime sensor vars ----------
float ax_g=0, ay_g=0, az_g=0;
float gx_dps=0, gy_dps=0, gz_dps=0;

// ---------- Orientation (complementary filter) ----------
float pitch_deg=0.0f, roll_deg=0.0f;
const float CF_ALPHA = 0.98f;

// ---------- Accel magnitude variance ----------
const int VAR_WIN = 64;           // ≈0.32s at 200 Hz
float aMagBuf[VAR_WIN];
int aMagIdx = 0;
bool aMagFilled = false;

// ---------- Task timers ----------
unsigned long lastIMUms = 0;         // 5 ms period
unsigned long lastGPSPrint = 0;      // 1000 ms status print
unsigned long lastUltraMs = 0;       // 50 ms ultrasonic
unsigned long lastMQ3 = 0;

// ---------- Helpers ----------
static inline float fastSqrt(float x) { return sqrtf(x); }

void pushVar(float v) {
  aMagBuf[aMagIdx] = v;
  aMagIdx = (aMagIdx + 1) % VAR_WIN;
  if (aMagIdx == 0) aMagFilled = true;
}

float rollingVariance() {
  int n = aMagFilled ? VAR_WIN : aMagIdx;
  if (n <= 1) return 0.0f;
  float s=0, s2=0;
  for (int i=0; i<n; i++) { s += aMagBuf[i]; s2 += aMagBuf[i]*aMagBuf[i]; }
  float mean = s / n;
  float var = (s2 / n) - mean*mean;
  return var < 0 ? 0 : var;
}

bool gyroIsStill() {
  return (fabsf(gx_dps) < GYRO_STILL_DPS &&
      fabsf(gy_dps) < GYRO_STILL_DPS &&
      fabsf(gz_dps) < GYRO_STILL_DPS);
}

void accelPitchRoll(float ax, float ay, float az, float &pitch, float &roll) {
  pitch = atan2f(-ax, fastSqrt(ay*ay + az*az)) * 180.0f / PI;
  roll  = atan2f( ay, az ) * 180.0f / PI;
}

void complementaryUpdate(float ax, float ay, float az, float gx, float gy) {
  float pitch_acc, roll_acc;
  accelPitchRoll(ax, ay, az, pitch_acc, roll_acc);
  float pitch_gyro = pitch_deg + gx * DT;
  float roll_gyro  =  roll_deg + gy * DT;
  pitch_deg = CF_ALPHA * pitch_gyro + (1.0f - CF_ALPHA) * pitch_acc;
  roll_deg  = CF_ALPHA * roll_gyro  + (1.0f - CF_ALPHA) * roll_acc;
}

// ---------- Sensor setup & calibration ----------
void setupMPU() {
  Wire.begin(21, 22, 400000); // SDA, SCL, 400 kHz
  if (!mpu.begin(0x68, &Wire)) {
    Serial.println(F("MPU6050 not found. Check wiring."));
    while (1) delay(1000);
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
}

void calibrateMPU() {
  Serial.println(F("Calibrating... keep still (~3s)"));
  float axSum=0, aySum=0, azSum=0, gxSum=0, gySum=0, gzSum=0;

  for (int i=0; i<CALIB_SAMPLES; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    float ax = a.acceleration.x / 9.80665f;
    float ay = a.acceleration.y / 9.80665f;
    float az = a.acceleration.z / 9.80665f;
    float gx = g.gyro.x * 180.0f / PI;
    float gy = g.gyro.y * 180.0f / PI;
    float gz = g.gyro.z * 180.0f / PI;

    axSum += ax; aySum += ay; azSum += az;
    gxSum += gx; gySum += gy; gzSum += gz;
    delay((int)(DT*1000)); // ~5ms
  }

  ax_bias = axSum / CALIB_SAMPLES;
  ay_bias = aySum / CALIB_SAMPLES;
  az_bias = azSum / CALIB_SAMPLES - 1.0f;  // remove 1g

  gx_bias = gxSum / CALIB_SAMPLES;
  gy_bias = gySum / CALIB_SAMPLES;
  gz_bias = gzSum / CALIB_SAMPLES;

  float p0, r0;
  accelPitchRoll(ax_bias, ay_bias, az_bias + 1.0f, p0, r0);
  pitch_deg = p0; roll_deg = r0;

  aMagIdx = 0; aMagFilled = false;
  for (int i=0; i<VAR_WIN; i++) aMagBuf[i] = 1.0f;

  Serial.println(F("Calibration done."));
}

// ---------- Crash detector (call at ~200 Hz) ----------
bool updateCrashDetector() {
  static unsigned long lastBlink = 0;

  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  ax_g = (a.acceleration.x / 9.80665f) - ax_bias;
  ay_g = (a.acceleration.y / 9.80665f) - ay_bias;
  az_g = (a.acceleration.z / 9.80665f) - az_bias;

  gx_dps = (g.gyro.x * 180.0f / PI) - gx_bias;
  gy_dps = (g.gyro.y * 180.0f / PI) - gy_bias;
  gz_dps = (g.gyro.z * 180.0f / PI) - gz_bias;

  float aMag = fastSqrt(ax_g*ax_g + ay_g*ay_g + az_g*az_g);
  pushVar(aMag);
  complementaryUpdate(ax_g, ay_g, az_g, gx_dps, gy_dps);

  switch (state) {
    case NORMAL: {
                   bool impact = (aMag >= IMPACT_G_MAG) ||
                     (fabsf(gx_dps) >= GYRO_SPIKE_DPS ||
                      fabsf(gy_dps) >= GYRO_SPIKE_DPS ||
                      fabsf(gz_dps) >= GYRO_SPIKE_DPS);
                   if (impact) {
                     state = IMPACT;
                     t_impact = millis();
                     pitch_at_impact = pitch_deg;
                     roll_at_impact  = roll_deg;
                     digitalWrite(LED_PIN, HIGH);
                   }
                   break;
                 }

    case IMPACT: {
                   state = ORIENT_CHECK;
                   break;
                 }

    case ORIENT_CHECK: {
                         unsigned long dt = millis() - t_impact;
                         float dPitch = fabsf(pitch_deg - pitch_at_impact);
                         float dRoll  = fabsf(roll_deg  - roll_at_impact);
                         bool poseChanged = (dPitch >= ORIENT_DELTA_DEG) || (dRoll >= ORIENT_DELTA_DEG);

                         if (poseChanged) {
                           state = STILL_CHECK;
                           t_still_start = 0;
                         } else if (dt > ORIENT_WINDOW_MS) {
                           state = NORMAL;
                           digitalWrite(LED_PIN, LOW);
                         }
                         break;
                       }

    case STILL_CHECK: {
                        float var = rollingVariance();
                        bool stillNow = gyroIsStill() && (var <= ACC_VAR_STILL);

                        if (stillNow) {
                          if (t_still_start == 0) t_still_start = millis();
                          if (millis() - t_still_start >= STILL_TIME_MS) {
                            state = COOLDOWN;
                            t_cooldown_start = millis();
                            return true; // CRASH fires once
                          }
                        } else {
                          t_still_start = 0;
                        }

                        if (millis() - t_impact > (ORIENT_WINDOW_MS + STILL_TIME_MS + 3000)) {
                          state = NORMAL;
                          digitalWrite(LED_PIN, LOW);
                        }
                        break;
                      }

    case COOLDOWN: {
                     if (millis() - lastBlink >= 200) {
                       lastBlink = millis();
                       digitalWrite(LED_PIN, !digitalRead(LED_PIN));
                     }
                     if (millis() - t_cooldown_start >= COOLDOWN_MS) {
                       state = NORMAL;
                       digitalWrite(LED_PIN, LOW);
                     }
                     break;
                   }
  }

  return false;
}

// ---------- Arduino boilerplate ----------
void setup() {
  Serial.begin(115200);
  delay(200);

  // Start AP
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(apIP, apGW, apMASK);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);
  Serial.println(ok ? "AP started" : "AP start FAILED");
  Serial.print("ESP32 AP IP: "); Serial.println(WiFi.softAPIP());
  Serial.print("Expect phone server at: http://"); Serial.print(PHONE_IP); Serial.println(":8080");

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  // IMU
  setupMPU();
  calibrateMPU();
  Serial.println(F("IMU Ready. Monitoring..."));

  // Ultrasonic
  pinMode(US016_RANGE_PIN, OUTPUT);
  digitalWrite(US016_RANGE_PIN, HIGH); // 3m range
  pinMode(VIBRATOR_MOTOR_PIN, OUTPUT);
  digitalWrite(VIBRATOR_MOTOR_PIN, LOW);

  // // Initialize previousDistance once
  // {
  //   int analogReadValue = analogRead(US016_OUT_PIN);
  //   float distanceMM = (float)analogReadValue / ADC_MAX_VALUE * currentMaxRangeMM;
  //   previousDistanceCM = distanceMM / 10.0;
  // }
  // Serial.println("Car Approach Detection System Started");
  // Serial.println("------------------------------------");

  // GPS
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, RXD2, TXD2);
  Serial.println("GPS Serial2 started at 9600");

  // MQ-3
  pinMode(PIN_DO, INPUT_PULLUP);
  analogReadResolution(12);
  Serial.println("\n[MQ-3] Ready. If sensor is disconnected, LED should stay OFF.");

  // Speed Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW); // buzzer off

  // Prime task timers
  lastIMUms = millis();
  lastGPSPrint = millis();
  lastUltraMs = millis();
  lastMQ3 = millis();
}

void loop() {
  unsigned long now = millis();

  // ---- Always feed GPS parser (non-blocking) ----
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }

  // ---- IMU crash detector at ~200 Hz ----
  if (now - lastIMUms >= (unsigned long)(DT * 1000.0f)) {
    lastIMUms += (unsigned long)(DT * 1000.0f); // maintain cadence
    if (updateCrashDetector()) {
      Serial.println(F("CRASH_DETECTED"));
      // Send SMS with GPS location/speed (or a "no location found" note)
      String sms = buildCrashSMS();
      postSMS(TO_NUMBER, sms);
    }
  }

  // ---- GPS status print every 1s ----
  if (now - lastGPSPrint >= 1000) {
    lastGPSPrint += 1000;

    if (gps.location.isValid()) {

      float v = gps.speed.kmph();
      Serial.print("GPS: ");
      Serial.print("LAT=");   Serial.print(gps.location.lat(), 6);
      Serial.print("  LON="); Serial.print(gps.location.lng(), 6);
      Serial.print("  SPEED(km/h)="); 
      Serial.println(v, 1);

      if (v >= SPEED_ALERT_KMPH) {
        digitalWrite(BUZZER_PIN, HIGH); // buzzer ON
      } else {
        digitalWrite(BUZZER_PIN, LOW);  // buzzer OFF
      }
    }else{
      // no valid speed → keep buzzer off
      digitalWrite(BUZZER_PIN, LOW);
      // Serial.println("GPS: no location found");
    }
  }

// ---- Ultrasonic at ~20 Hz (50 ms) ----
if (now - lastUltraMs >= 50) {
  lastUltraMs += 50;

  int analogReadValue = analogRead(US016_OUT_PIN);
  float currentDistanceMM = (float)analogReadValue / ADC_MAX_VALUE * currentMaxRangeMM;
  float currentDistanceCM = currentDistanceMM / 10.0;

  const float TRIGGER_CM = 70.0; // Vibrate when closer than this
  static bool wasOutsideRange = true; // Tracks if object was outside range (> 70 cm) previously
  static bool vibActive = false; // Tracks if motor is currently vibrating

  // Serial.println(currentDistanceCM);
  // Serial.println(" CM");

  // Detect transition from > 70 cm to ≤ 70 cm
  if (wasOutsideRange && currentDistanceCM <= TRIGGER_CM && !vibActive) {
    vibActive = true;
    wasOutsideRange = false;
    digitalWrite(VIBRATOR_MOTOR_PIN, HIGH);
    vibOffAt = millis() + 1000; // Set 1-second vibration
    Serial.println("TRIGGER: Object entered range -> VIBRATOR ON");
  }

  // Reset state when object moves out of range (> 70 cm)
  if (currentDistanceCM > TRIGGER_CM) {
    wasOutsideRange = true;
  }

  // ---- Vibrator off timer ----
  if (vibActive && (long)(millis() - vibOffAt) >= 0) {
    vibActive = false;
    digitalWrite(VIBRATOR_MOTOR_PIN, LOW);
    Serial.println("VIBRATOR OFF");
  }
}


// ---- Alcohol detection (MQ-3) every 3 seconds ----
  if (now - lastMQ3 >= 3000) {
    lastMQ3 = now;
    int doVal = digitalRead(PIN_DO);
    bool detected = (doVal == LOW); // Comparator active-low
    int ao = analogRead(PIN_AO);
    Serial.print("MQ3 DO="); Serial.print(doVal);
    Serial.print("  AO="); Serial.print(ao);
    Serial.print("  detected=");
    Serial.println(detected ? "YES" : "no");

    if (detected && !sirenActive) {
      sirenActive = true;
      Serial.println("Alcohol detected! Starting siren.");
      playSiren(); // Play ~4.8-second siren
      sirenOffAt = now + 30000; // 30-second cooldown
    }
  }

  // ---- Siren cooldown timer ----
  if (sirenActive && (long)(now - sirenOffAt) >= 0) {
    sirenActive = false;
  }
}