// =====================================================================
// 自走車：前 30 秒依路徑自動行駛（測程法）→ 結束後切換為遙控手動
// 硬體：Teensy 4.x + 2×TB6612 + 4 輪霍爾編碼器 + FS-iA6B (PPM) + 爪舵機
// =====================================================================
#include <Encoder.h>
#include <Servo.h>
#include <PulsePosition.h>
#include <math.h>

#define ENC_DEBUG 1   // 1 = 每 200ms 從 USB Serial 印出編碼器與位姿；確認完可改 0

// ---------------------------------------------------------------------
// 1. 腳位（馬達腳位沿用 0725_JGBmotor_control）
// ---------------------------------------------------------------------
const int STBY = 6;

struct Motor { uint8_t pwm, in1, in2; int8_t dir; };  // dir：安裝反相修正
enum { LF, LR, RF, RR };
const Motor M[4] = {
  {  3,  5,  4, +1 },   // 左前
  { 12, 10, 11, -1 },   // 左後（反相）
  { 23, 18, 19, +1 },   // 右前
  { 13, 15, 14, -1 }    // 右後（反相）
};

const int PPM_PIN        = 9;
const int CLAW_SERVO_PIN = 35;   // 沿用 0725 的 996 腳位；若是 Teensy 4.0 沒有 35，可改 22
const int CLAW_ON = 180, CLAW_STOP = 90;

// 編碼器 (綠, 黃)：前左 0,1 / 前右 20,21 / 後左 7,8 / 後右 16,17
Encoder encFL(0, 1), encFR(20, 21), encRL(7, 8), encRR(16, 17);
// [可修改] 若某輪「前進時計數變負」，把該輪改成 -1（用 ENC_DEBUG 檢查）
const int8_t S_FL = +1, S_RL = +1, S_FR = +1, S_RR = +1;

// ---------------------------------------------------------------------
// 2. 參數
// ---------------------------------------------------------------------
const unsigned long AUTO_MAX_MS     = 30000UL;  // 自動模式上限（秒數在這改）
const unsigned long START_DELAY_MS  = 1500UL;   // 上電後先等待，再開始自動
const unsigned long TICK_MS         = 10;       // 控制週期（固定 100Hz，PID 才穩）
const unsigned long SETTLE_MS       = 150;      // 每段動作結束後煞停等待
const unsigned long STEP_TIMEOUT_MS = 10000;    // 單一步驟逾時 → 中止自動
const unsigned long STALL_MS        = 1000;     // 編碼器 1 秒沒動 → 中止自動
const unsigned long RX_TIMEOUT_MS   = 250;      // 遙控訊號中斷多久就停車

// 遙控通道
const int CH_STEER = 1, CH_THROTTLE = 2, CH_CLAW = 7;

// 車體與編碼器 [可修改]
const float GEAR_RATIO     = 30.0f;
const float MOTOR_CPR      = 11.0f;
const float TICKS_PER_CM   = MOTOR_CPR * 4.0f * GEAR_RATIO / (3.14159265f * 6.5f); // 輪徑 6.5cm
const float WHEEL_TRACK_CM = 34.0f;   // 實測轉角偏小就調大、偏大就調小（四輪滑動轉向有效輪距較大）

// 控制參數 [可修改]
const int   MOVE_PWM   = 115;
const int   MIN_MOVE   = 45;
const int   TURN_PWM   = 100;
const int   MIN_TURN   = 60;
const float KP_SYNC    = 6.0f;    // 左右差 1cm → 修正 6 PWM
const float KP_TURN    = 120.0f;  // PWM / rad
const float RAMP_PER_CM= 4.0f;    // 接近終點每 cm 降 4 PWM（減速）
const float ANGLE_TOL  = 0.05f;   // 約 3°
const int   SLEW       = 15;      // 每個週期最大 PWM 變化量（軟啟動、防打滑）

const float DEG2RAD = 0.01745329f, RAD2DEG = 57.29578f;

// ---------------------------------------------------------------------
// 3. 馬達輸出（含加減速限制）
// ---------------------------------------------------------------------
int curL = 0, curR = 0;

void setMotor(const Motor &m, int v) {
  v = constrain(v * m.dir, -255, 255);
  if (v > 0)      { digitalWrite(m.in1, HIGH); digitalWrite(m.in2, LOW);  analogWrite(m.pwm,  v); }
  else if (v < 0) { digitalWrite(m.in1, LOW);  digitalWrite(m.in2, HIGH); analogWrite(m.pwm, -v); }
  else            { digitalWrite(m.in1, LOW);  digitalWrite(m.in2, LOW);  analogWrite(m.pwm, 0);  }
}

void applyOutput(int l, int r) {
  setMotor(M[LF], l); setMotor(M[LR], l);
  setMotor(M[RF], r); setMotor(M[RR], r);
}

// 目標值經斜率限制後輸出
void output(int l, int r) {
  l = constrain(l, -255, 255);
  r = constrain(r, -255, 255);
  curL += constrain(l - curL, -SLEW, SLEW);
  curR += constrain(r - curR, -SLEW, SLEW);
  applyOutput(curL, curR);
}

// TB6612 短路煞車（IN1=IN2=HIGH），自動模式每段結束用，讓停點更準
void brakeAll() {
  curL = curR = 0;
  for (int i = 0; i < 4; i++) {
    digitalWrite(M[i].in1, HIGH); digitalWrite(M[i].in2, HIGH);
    analogWrite(M[i].pwm, 255);
  }
}

// ---------------------------------------------------------------------
// 4. 測程法
// ---------------------------------------------------------------------
struct Pose { float x, y, th; } pose = {0, 0, 0};   // cm, cm, rad（左轉為正）
long  lastT[4] = {0, 0, 0, 0};                      // FL RL FR RR
float cumL = 0, cumR = 0;                           // 左/右側累積行駛距離 (cm)
long  movedAbs = 0;                                 // 本週期編碼器總變化量（偵測卡死）

float normA(float a) {
  while (a >  3.14159265f) a -= 6.2831853f;
  while (a < -3.14159265f) a += 6.2831853f;
  return a;
}

void readTicks(long t[4]) {
  t[0] = S_FL * encFL.read(); t[1] = S_RL * encRL.read();
  t[2] = S_FR * encFR.read(); t[3] = S_RR * encRR.read();
}

void resetOdometry() {
  encFL.write(0); encFR.write(0); encRL.write(0); encRR.write(0);
  for (int i = 0; i < 4; i++) lastT[i] = 0;
  cumL = cumR = 0; pose = {0, 0, 0};
}

void updateOdometry() {
  long t[4]; readTicks(t);
  long d[4];
  movedAbs = 0;
  for (int i = 0; i < 4; i++) { d[i] = t[i] - lastT[i]; lastT[i] = t[i]; movedAbs += labs(d[i]); }

  float dL = 0.5f * (d[0] + d[1]) / TICKS_PER_CM;
  float dR = 0.5f * (d[2] + d[3]) / TICKS_PER_CM;
  cumL += dL; cumR += dR;

  float dc  = 0.5f * (dL + dR);
  float dth = (dR - dL) / WHEEL_TRACK_CM;
  float mid = pose.th + 0.5f * dth;
  pose.x += dc * cosf(mid);
  pose.y += dc * sinf(mid);
  pose.th = normA(pose.th + dth);
}

// ---------------------------------------------------------------------
// 5. 路徑佇列（只有 4 種指令）
// ---------------------------------------------------------------------
enum Cmd : uint8_t { C_TURN, C_MOVE, C_CLAW, C_HOME };
struct Step { Cmd type; float a, b; };

const int MAX_STEPS = 20;
Step path[MAX_STEPS];
int  nSteps = 0, idx = 0;

void addStep(Cmd t, float a, float b = 0) { if (nSteps < MAX_STEPS) path[nSteps++] = {t, a, b}; }
void insertStep(int at, Step s) {
  if (nSteps >= MAX_STEPS) return;
  for (int i = nSteps; i > at; i--) path[i] = path[i - 1];
  path[at] = s; nSteps++;
}

void turn(float deg)                   { addStep(C_TURN, deg); }          // 左轉為正、右轉為負
void forward(float cm)                 { addStep(C_MOVE, cm); }           // 負數 = 後退
void claw(float angle, float holdMs)   { addStep(C_CLAW, angle, holdMs); }// 轉到 angle，並等待 holdMs
void goHome()                          { addStep(C_HOME, 0); }            // 回到起點並轉回原方向

// [可修改] 前 30 秒的路徑
void buildPath() {
  turn(90);
  forward(100);
  turn(-90);
  forward(100);
  turn(-45);
  forward(100);
  goHome();
  // 爪控範例： claw(CLAW_ON, 800);  claw(CLAW_STOP, 0);
}

// ---------------------------------------------------------------------
// 6. 自動模式執行器
// ---------------------------------------------------------------------
bool autoMode = false;
unsigned long autoStart = 0, stepStart = 0, lastProgress = 0, settleUntil = 0;
bool  stepInit = false;
float tgtTh = 0, sL = 0, sR = 0, mvDist = 0;
int   mvDir = 1, turnSign = 1;
Servo clawServo;

void endAuto(const char *why) {
  brakeAll();
  autoMode = false;
  Serial.print("AUTO END: "); Serial.println(why);
}

void finishStep(unsigned long now, bool settle) {
  brakeAll();
  idx++; stepInit = false;
  if (settle) settleUntil = now + SETTLE_MS;
}

// 回傳 true = 路徑全部完成
bool runAuto(unsigned long now) {
  if (idx >= nSteps) return true;
  if (now < settleUntil) return false;

  Step &s = path[idx];

  if (s.type == C_HOME) {          // 執行當下依實際位姿展開成 轉向→前進→轉回
    float dist = hypotf(pose.x, pose.y);
    if (dist < 3.0f) {
      s = {C_TURN, normA(-pose.th) * RAD2DEG, 0};
    } else {
      float ang = atan2f(-pose.y, -pose.x);
      s = {C_TURN, normA(ang - pose.th) * RAD2DEG, 0};
      insertStep(idx + 1, {C_MOVE, dist, 0});
      insertStep(idx + 2, {C_TURN, normA(-ang) * RAD2DEG, 0});
    }
    return false;
  }

  if (!stepInit) {
    stepInit = true; stepStart = now; lastProgress = now;
    if (s.type == C_TURN) {
      tgtTh = normA(pose.th + s.a * DEG2RAD);
      turnSign = (normA(tgtTh - pose.th) >= 0) ? 1 : -1;
    } else if (s.type == C_MOVE) {
      sL = cumL; sR = cumR;
      mvDir = (s.a < 0) ? -1 : 1;
      mvDist = fabsf(s.a);
    } else if (s.type == C_CLAW) {
      clawServo.write((int)s.a);
    }
  }

  if (now - stepStart > STEP_TIMEOUT_MS) { endAuto("step timeout"); return false; }

  if (s.type == C_CLAW) {
    if (now - stepStart >= (unsigned long)s.b) finishStep(now, false);
    return false;
  }

  // 編碼器卡死 / 接線錯誤保護
  if (movedAbs > 2) lastProgress = now;
  if (now - lastProgress > STALL_MS) { endAuto("encoder stalled"); return false; }

  if (s.type == C_TURN) {
    float err = normA(tgtTh - pose.th);
    bool crossed = ((err >= 0) ? 1 : -1) != turnSign;       // 越過目標也算完成，避免來回抖動
    if (fabsf(err) <= ANGLE_TOL || crossed) { finishStep(now, true); return false; }
    int dir = (err > 0) ? 1 : -1;
    int mag = (int)constrain(fabsf(err) * KP_TURN, MIN_TURN, TURN_PWM);
    output(-dir * mag, dir * mag);
    return false;
  }

  // C_MOVE
  float pL = (cumL - sL) * mvDir;
  float pR = (cumR - sR) * mvDir;
  float prog = 0.5f * (pL + pR);
  if (prog >= mvDist) { finishStep(now, true); return false; }

  float remain = mvDist - prog;
  int spd  = (int)min((float)MOVE_PWM, MIN_MOVE + remain * RAMP_PER_CM);
  int corr = (int)constrain((pL - pR) * KP_SYNC, -25.0f, 25.0f);  // 左快 → 左減、右加
  output(mvDir * max(0, spd - corr), mvDir * max(0, spd + corr));
  return false;
}

// ---------------------------------------------------------------------
// 7. 手動遙控（含訊號遺失保護）
// ---------------------------------------------------------------------
PulsePositionInput ReceiverInput(RISING);
float rx[10] = {0};
unsigned long lastRxMs = 0;
bool rxEver = false;

void readReceiver(unsigned long now) {
  int n = ReceiverInput.available();
  if (n > 0) {
    for (int i = 0; i < min(n, 10); i++) rx[i] = ReceiverInput.read(i + 1);
    lastRxMs = now; rxEver = true;
  }
}

// 1500 ± 3us 死區，輸出 -255~255
int stick(float us) {
  if (us < 500.0f) return 0;
  float d = us - 1500.0f, a = fabsf(d);
  if (a <= 3.0f) return 0;
  int v = (int)((a - 3.0f) * 255.0f / 497.0f);
  return (d > 0) ? min(v, 255) : -min(v, 255);
}

void runManual(unsigned long now) {
  readReceiver(now);
  if (!rxEver || now - lastRxMs > RX_TIMEOUT_MS) {   // 沒訊號 → 停車
    output(0, 0);
    clawServo.write(CLAW_STOP);
    return;
  }
  int thr = stick(rx[CH_THROTTLE - 1]);
  int str = stick(rx[CH_STEER - 1]);
  output(thr + str, thr - str);
  clawServo.write(rx[CH_CLAW - 1] > 1700.0f ? CLAW_ON : CLAW_STOP);
}

// ---------------------------------------------------------------------
// 8. setup / loop
// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  for (int i = 0; i < 4; i++) {
    pinMode(M[i].pwm, OUTPUT); pinMode(M[i].in1, OUTPUT); pinMode(M[i].in2, OUTPUT);
    analogWriteFrequency(M[i].pwm, 20000);
  }
  applyOutput(0, 0);

  clawServo.attach(CLAW_SERVO_PIN, 544, 2400);
  clawServo.write(CLAW_STOP);
  ReceiverInput.begin(PPM_PIN);

  buildPath();
  delay(START_DELAY_MS);          // 等車放穩、遙控連線
  resetOdometry();
  autoStart = millis();
  autoMode = true;
}

void loop() {
  static unsigned long lastTick = 0, lastDbg = 0;
  unsigned long now = millis();
  if (now - lastTick < TICK_MS) return;
  lastTick = now;

  updateOdometry();

  if (autoMode) {
    if (runAuto(now))                         endAuto("path done");
    else if (now - autoStart >= AUTO_MAX_MS)  endAuto("30s limit");
  } else {
    runManual(now);
  }

#if ENC_DEBUG
  if (now - lastDbg >= 200) {
    lastDbg = now;
    long t[4]; readTicks(t);
    Serial.print(autoMode ? "AUTO " : "MAN  ");
    Serial.print("step:"); Serial.print(idx);
    Serial.print(" FL:"); Serial.print(t[0]); Serial.print(" RL:"); Serial.print(t[1]);
    Serial.print(" FR:"); Serial.print(t[2]); Serial.print(" RR:"); Serial.print(t[3]);
    Serial.print(" x:"); Serial.print(pose.x, 1); Serial.print(" y:"); Serial.print(pose.y, 1);
    Serial.print(" th:"); Serial.println(pose.th * RAD2DEG, 1);
  }
#endif
}
