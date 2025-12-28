#include <Arduino.h>
#include <ESP32Encoder.h>
#include <math.h>

// ================== MOTOR CONFIG ==================
const bool INVERT_A = false; // Motor Trái
const bool INVERT_B = true;  // Motor Phải

// Motor A (Trái)
#define AIN1 27u
#define AIN2 26
#define PWMA_PIN 25

// Motor B (Phải)
#define BIN1 19
#define BIN2 18
#define PWMB_PIN 5

#define STBY 21
#define LED_PIN 2

#define PWM_FREQ 20000
#define PWM_RES 8
#define PWM_CHANNEL_A 0
#define PWM_CHANNEL_B 1

#define ENC1_A 23
#define ENC1_B 22
#define ENC2_A 17
#define ENC2_B 16

ESP32Encoder encoderLeft;
ESP32Encoder encoderRight;

// ================== TUNING (CHỈNH Ở ĐÂY) ==================
static const float TICKS_PER_REV = 1000.0f;   // tick / 1 vòng bánh (half-quad)
static const uint32_t CONTROL_DT_MS = 20;     // 50 Hz
static const uint32_t LOG_DT_MS = 50;

static float KP = 0.015f;
static float KI = 0.006f;
static float KD = 0.0f;       // khuyên để 0 cho mượt

// lọc RPM đo (EMA)
static const float TAU_RPM = 0.12f;           // 0.08~0.20s

// slew-rate giới hạn độ “giật” của PWM output
static const float DU_MAX = 0.04f;            // mỗi 20ms đổi tối đa 0.04

// cân 2 bánh khi đi thẳng (dynamic sync)
static const float SYNC_K = 0.0020f;          // trim theo (rpmR - rpmL)
static const float STRAIGHT_RPM_EPS = 8.0f;   // ngưỡng coi là "đi thẳng" (rpm)

// giới hạn/anti-windup
static const float OUT_LIMIT = 1.0f;          // output chuẩn hóa [-1..1]
static const float I_LIMIT = 0.8f;            // anti-windup

// ---- fixed trim để 2 bánh chạy đều khi đi thẳng ----
static const float GAIN_L = 1.000f;
static const float GAIN_R = 0.985f;           // bánh phải nhanh hơn 1–2% -> giảm ~1.5% (tune 0.98~0.99)

// ================== STATE ==================
unsigned long lastCmdTime = 0;
unsigned long lastLogTime = 0;
unsigned long lastControlTime = 0;

enum ControlMode { OPEN_LOOP, SPEED_PID };
ControlMode mode = SPEED_PID; // mặc định dùng PID

float sp_rpm_left = 0.0f;
float sp_rpm_right = 0.0f;

float ol_u_left = 0.0f;
float ol_u_right = 0.0f;

int64_t prevCountLeft = 0;
int64_t prevCountRight = 0;

static float rpmL_f = 0.0f, rpmR_f = 0.0f;   // rpm filtered
static float uL_prev = 0.0f, uR_prev = 0.0f; // for slew

// ================== HELPERS ==================
static inline float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

void setMotor(int pin1, int pin2, int pwmChannel, float u, bool invert) {
  if (invert) u = -u;
  u = clampf(u, -1.0f, 1.0f);

  int duty = (int)(fabsf(u) * 255.0f);

  // deadzone nhỏ
  if (duty < 5) {
    duty = 0;
    u = 0;
  }

  if (u > 0) {
    digitalWrite(pin1, HIGH); digitalWrite(pin2, LOW);
  } else if (u < 0) {
    digitalWrite(pin1, LOW); digitalWrite(pin2, HIGH);
  } else {
    digitalWrite(pin1, LOW); digitalWrite(pin2, LOW);
    duty = 0;
  }

  ledcWrite(pwmChannel, duty);
}

void stopMotors() {
  ledcWrite(PWM_CHANNEL_A, 0);
  ledcWrite(PWM_CHANNEL_B, 0);
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
}

// ================== PID ==================
struct PID {
  float kp, ki, kd;
  float integ;
  float prevMeas;
  bool first;

  PID(float p, float i, float d) : kp(p), ki(i), kd(d), integ(0), prevMeas(0), first(true) {}

  void reset() { integ = 0; prevMeas = 0; first = true; }

  float update(float sp, float meas, float dt) {
    float err = sp - meas;

    // I
    integ += ki * err * dt;
    integ = clampf(integ, -I_LIMIT, I_LIMIT);

    // D on measurement (mượt hơn)
    float deriv = 0.0f;
    if (!first) deriv = -(meas - prevMeas) / dt;
    first = false;
    prevMeas = meas;

    float out = kp * err + integ + kd * deriv;
    return clampf(out, -OUT_LIMIT, OUT_LIMIT);
  }
};

PID pidLeft(KP, KI, KD);
PID pidRight(KP, KI, KD);

// ================== SERIAL PARSE ==================
bool parseTwoFloats(const String &data, float &a, float &b) {
  a = 0; b = 0;
  int s1 = data.indexOf(' ');
  if (s1 < 0) return false;
  int s2 = data.indexOf(' ', s1 + 1);
  if (s2 < 0) {
    a = data.substring(s1 + 1).toFloat();
    b = 0;
    return true;
  }
  a = data.substring(s1 + 1, s2).toFloat();
  b = data.substring(s2 + 1).toFloat();
  return true;
}

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(10);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT); pinMode(LED_PIN, OUTPUT);

  digitalWrite(STBY, HIGH);

  ledcSetup(PWM_CHANNEL_A, PWM_FREQ, PWM_RES);
  ledcSetup(PWM_CHANNEL_B, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMA_PIN, PWM_CHANNEL_A);
  ledcAttachPin(PWMB_PIN, PWM_CHANNEL_B);

  encoderLeft.attachHalfQuad(ENC1_A, ENC1_B);
  encoderRight.attachHalfQuad(ENC2_A, ENC2_B);
  encoderLeft.clearCount();
  encoderRight.clearCount();

  prevCountLeft = encoderLeft.getCount();
  prevCountRight = encoderRight.getCount();

  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, HIGH); delay(100);
    digitalWrite(LED_PIN, LOW); delay(100);
  }

  lastCmdTime = millis();
  lastControlTime = millis();
  lastLogTime = millis();

  Serial.println("Ready.");
  Serial.println("Commands:");
  Serial.println("  r rpmL rpmR   (speed PID)");
  Serial.println("  v uL uR       (open-loop [-1..1])");
  Serial.println("  p kp ki kd    (set PID gains)");
}

// ================== LOOP ==================
void loop() {
  // --------- READ COMMAND ----------
  if (Serial.available() > 0) {
    String data = Serial.readStringUntil('\n');
    data.trim();
    if (data.length() > 0) {
      char cmd = data.charAt(0);
      float a, b;

      if (cmd == 'r' && parseTwoFloats(data, a, b)) {
        mode = SPEED_PID;
        sp_rpm_left = a;
        sp_rpm_right = b;
        lastCmdTime = millis();
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      }
      else if (cmd == 'v' && parseTwoFloats(data, a, b)) {
        mode = OPEN_LOOP;
        ol_u_left = clampf(a, -1.0f, 1.0f);
        ol_u_right = clampf(b, -1.0f, 1.0f);
        lastCmdTime = millis();
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
      }
      else if (cmd == 'p') {
        // p kp ki kd
        int s1 = data.indexOf(' ');
        int s2 = (s1 >= 0) ? data.indexOf(' ', s1 + 1) : -1;
        int s3 = (s2 >= 0) ? data.indexOf(' ', s2 + 1) : -1;
        if (s1 >= 0 && s2 >= 0 && s3 >= 0) {
          KP = data.substring(s1 + 1, s2).toFloat();
          KI = data.substring(s2 + 1, s3).toFloat();
          KD = data.substring(s3 + 1).toFloat();
          pidLeft.kp = KP; pidLeft.ki = KI; pidLeft.kd = KD;
          pidRight.kp = KP; pidRight.ki = KI; pidRight.kd = KD;
          pidLeft.reset(); pidRight.reset();
          Serial.print("PID updated: KP="); Serial.print(KP);
          Serial.print(" KI="); Serial.print(KI);
          Serial.print(" KD="); Serial.println(KD);
        }
      }
    }
  }

  // --------- CONTROL UPDATE ----------
  unsigned long now = millis();
  if (now - lastControlTime >= CONTROL_DT_MS) {
    float dt = (now - lastControlTime) / 1000.0f;
    lastControlTime = now;

    // encoder delta
    int64_t cL = encoderLeft.getCount();
    int64_t cR = encoderRight.getCount();
    int64_t dL = cL - prevCountLeft;
    int64_t dR = cR - prevCountRight;
    prevCountLeft = cL;
    prevCountRight = cR;

    // rpm raw (signed)
    float ticksPerSecL = (dt > 0) ? ((float)dL / dt) : 0.0f;
    float ticksPerSecR = (dt > 0) ? ((float)dR / dt) : 0.0f;

    float rpmL_raw = (ticksPerSecL * 60.0f) / TICKS_PER_REV;
    float rpmR_raw = (ticksPerSecR * 60.0f) / TICKS_PER_REV;

    // low-pass filter rpm
    float alpha = dt / (TAU_RPM + dt);
    rpmL_f = rpmL_f + alpha * (rpmL_raw - rpmL_f);
    rpmR_f = rpmR_f + alpha * (rpmR_raw - rpmR_f);

    // watchdog: mất lệnh lâu -> setpoint = 0
    if (now - lastCmdTime > 500) { // 0.5s không có lệnh mới
      sp_rpm_left = 0;
      sp_rpm_right = 0;
      ol_u_left = 0;
      ol_u_right = 0;
    }

    float uL = 0.0f, uR = 0.0f;

    if (mode == OPEN_LOOP) {
      uL = ol_u_left;
      uR = ol_u_right;
    } else {
      // PID speed
      uL = pidLeft.update(sp_rpm_left, rpmL_f, dt);
      uR = pidRight.update(sp_rpm_right, rpmR_f, dt);

      // ====== SYNC khi đi thẳng ======
      float spDiff = fabsf(sp_rpm_left - sp_rpm_right);
      bool sameDir = (sp_rpm_left * sp_rpm_right) >= 0.0f;

      if (sameDir && spDiff < STRAIGHT_RPM_EPS) {
        float diff = (rpmR_f - rpmL_f);       // nếu R nhanh hơn -> diff > 0
        float trim = SYNC_K * diff;
        uL += trim;
        uR -= trim;
      }

      uL = clampf(uL, -OUT_LIMIT, OUT_LIMIT);
      uR = clampf(uR, -OUT_LIMIT, OUT_LIMIT);
    }

    // slew-rate limit (smooth PWM)
    auto slew = [&](float u, float &u_prev) {
      float du = u - u_prev;
      if (du >  DU_MAX) du =  DU_MAX;
      if (du < -DU_MAX) du = -DU_MAX;
      u_prev += du;
      return u_prev;
    };

    uL = slew(uL, uL_prev);
    uR = slew(uR, uR_prev);

    // fixed trim (để 2 bánh chạy đều hơn khi đi thẳng)
    uL *= GAIN_L;
    uR *= GAIN_R;
    uL = clampf(uL, -OUT_LIMIT, OUT_LIMIT);
    uR = clampf(uR, -OUT_LIMIT, OUT_LIMIT);

    setMotor(AIN1, AIN2, PWM_CHANNEL_A, uL, INVERT_A);
    setMotor(BIN1, BIN2, PWM_CHANNEL_B, uR, INVERT_B);

    // safety stop nếu quá lâu không có lệnh
    if (now - lastCmdTime > 5000) {
      stopMotors();
      pidLeft.reset();
      pidRight.reset();
      rpmL_f = rpmR_f = 0;
      uL_prev = uR_prev = 0;
    }
  }

  // --------- LOG encoder counts (giữ format cũ) ----------
  if (now - lastLogTime > LOG_DT_MS) {
    Serial.print("e ");
    Serial.print((long)encoderLeft.getCount());
    Serial.print(" ");
    Serial.println((long)encoderRight.getCount());
    lastLogTime = now;
  }
}
