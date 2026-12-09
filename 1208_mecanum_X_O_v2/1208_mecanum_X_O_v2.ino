// =====================================================================
// 麥克納姆輪自走車 v2：前 N 秒依路徑自動行駛（測程法）→ 結束後遙控手動
// - 每一步可單獨設定「距離」與「速度%」
// - 場地相關設定（時間、路徑）全部在 path_config.h
// - Serial 會顯示路徑表、每步說明、目標/實際距離、實測速度
// 硬體：Teensy 4.x + 2×TB6612 + 4 輪霍爾編碼器 + FS-iA6B (PPM) + 爪舵機
// =====================================================================
#include <Encoder.h>
#include <Servo.h>
#include <PulsePosition.h>
#include <math.h>

#define ENC_DEBUG 1   // 1 = 每 200ms 印出編碼器、位姿與實測速度；確認完可改 0

// ---------------------------------------------------------------------
// 0. 底盤型式 [可修改]
// ---------------------------------------------------------------------
// 1 = 左平移時：左前退、右前進、左後進、右後退；0 = 相反（請以實測為準）
#define MECANUM_STANDARD 1

const float LX_CM = 10.0f;   // 輪心到車體中心：前後方向（軸距 / 2）
const float LY_CM = 17.0f;   // 輪心到車體中心：左右方向（輪距 / 2）；正方形時 LX = LY

const float YAW_SCALE    = 1.0f;   // 轉向校正係數（實測後調整）
const float STRAFE_SCALE = 1.0f;   // 側移校正係數（實測後調整）

// ---------------------------------------------------------------------
// 1. 腳位
// ---------------------------------------------------------------------
const int STBY = 6;

struct Motor { uint8_t pwm, in1, in2; int8_t dir; };
// 順序 = FL, RL, FR, RR（與編碼器順序一致）；請確保「+PWM = 該輪往車頭方向轉」
const Motor M[4] = {
  {  3,  5,  4, +1 },   // 左前 FL
  { 12, 10, 11, -1 },   // 左後 RL
  { 23, 18, 19, +1 },   // 右前 FR
  { 13, 15, 14, -1 }    // 右後 RR
};

const int PPM_PIN        = 9;
const int CLAW_SERVO_PIN = 35;
const int CLAW_ON = 180, CLAW_STOP = 90;

Encoder encFL(0, 1), encFR(20, 21), encRL(7, 8), encRR(16, 17);
const int8_t S_FL = +1, S_RL = +1, S_FR = +1, S_RR = +1;   // 前進時計數變負 → 改 -1

// ---------------------------------------------------------------------
// 2. 硬體相關參數（換場地不用改）
// ---------------------------------------------------------------------
const unsigned long TICK_MS         = 10;
const unsigned long SETTLE_MS       = 150;
const unsigned long STEP_TIMEOUT_MS = 10000;
const unsigned long STALL_MS        = 1000;
const unsigned long RX_TIMEOUT_MS   = 250;

// 遙控通道（FS-iA6B：CH1 右搖桿左右、CH2 右搖桿上下、CH4 左搖桿左右）
const int CH_STRAFE = 1, CH_FORWARD = 2, CH_YAW = 4, CH_CLAW = 7;

const float GEAR_RATIO   = 30.0f;
const float MOTOR_CPR    = 11.0f;
const float TICKS_PER_CM = MOTOR_CPR * 4.0f * GEAR_RATIO / (3.14159265f * 6.5f);  // 輪徑 6.5cm

// 速度對照：速度% 0~100 會對應到 [MIN, MAX] PWM（MAX 不是 255，留餘裕給修正）
const float MIN_MOVE_PWM = 45,  MAX_MOVE_PWM = 200;
const float MIN_TURN_PWM = 60,  MAX_TURN_PWM = 140;
const float DEFAULT_MOVE_SPD = 45;   // 約等於 115 PWM
const float DEFAULT_TURN_SPD = 50;   // 約等於 100 PWM

const float KP_TURN     = 120.0f;  // PWM / rad
const float KP_HEAD     = 60.0f;   // 平移時航向保持
const float KP_CROSS    = 4.0f;    // 平移時橫向偏移修正
const float RAMP_PER_CM = 4.0f;    // 距終點每 cm 降 4 PWM。衝過頭 → 調大；太慢到不了 → 調小
const float ANGLE_TOL   = 0.05f;   // 約 3°
const int   SLEW        = 15;

// 僅用於開機時「粗估」總時間：用 Serial 的 v: 讀值校正（係數 = 實測速度 ÷ PWM）
const float CM_PER_S_PER_PWM  = 0.25f;
const float DEG_PER_S_PER_PWM = 1.0f;

const float DEG2RAD = 0.01745329f, RAD2DEG = 57.29578f;

float movePwm(float pct) { return MIN_MOVE_PWM + (MAX_MOVE_PWM - MIN_MOVE_PWM) * constrain(pct, 0.0f, 100.0f) / 100.0f; }
float turnPwm(float pct) { return MIN_TURN_PWM + (MAX_TURN_PWM - MIN_TURN_PWM) * constrain(pct, 0.0f, 100.0f) / 100.0f; }

// ---------------------------------------------------------------------
// 3. 麥輪運動學：輪速 u_i = vx + T_i*vy + w*r_i
// ---------------------------------------------------------------------
#if MECANUM_STANDARD
const int8_t TS[4] = { -1, +1, +1, -1 };   // FL, RL, FR, RR
#else
const int8_t TS[4] = { +1, -1, -1, +1 };
#endif
const float PX[4] = { +LX_CM, -LX_CM, +LX_CM, -LX_CM };
const float PY[4] = { +LY_CM, +LY_CM, -LY_CM, -LY_CM };

float rotC[4], rotDen = 0, rotPeak = 0;
bool  canRotate = true;

void initKinematics() {
  rotDen = 0; rotPeak = 0;
  for (int i = 0; i < 4; i++) {
    rotC[i] = -PY[i] + TS[i] * PX[i];
    rotDen += rotC[i] * rotC[i];
    rotPeak = fmaxf(rotPeak, fabsf(rotC[i]));
  }
  canRotate = (rotPeak > 1.0f);   // O 型 + 正方形 → false（無法旋轉、量不到航向）
}

// ---------------------------------------------------------------------
// 4. 馬達輸出
// ---------------------------------------------------------------------
float cur[4] = {0, 0, 0, 0};

void setMotor(const Motor &m, int v) {
  v = constrain(v * m.dir, -255, 255);
  if (v > 0)      { digitalWrite(m.in1, HIGH); digitalWrite(m.in2, LOW);  analogWrite(m.pwm,  v); }
  else if (v < 0) { digitalWrite(m.in1, LOW);  digitalWrite(m.in2, HIGH); analogWrite(m.pwm, -v); }
  else            { digitalWrite(m.in1, LOW);  digitalWrite(m.in2, LOW);  analogWrite(m.pwm, 0);  }
}

// vx：前進、vy：向左、w：逆時針（單位 PWM；w 為轉最快那顆輪的 PWM）
void drive(float vx, float vy, float w) {
  if (!canRotate) w = 0;
  float u[4], peak = 0;
  for (int i = 0; i < 4; i++) {
    float r = canRotate ? rotC[i] / rotPeak : 0;
    u[i] = vx + TS[i] * vy + w * r;
    peak = fmaxf(peak, fabsf(u[i]));
  }
  float k = (peak > 255.0f) ? 255.0f / peak : 1.0f;
  for (int i = 0; i < 4; i++) {
    cur[i] += constrain(u[i] * k - cur[i], -(float)SLEW, (float)SLEW);
    setMotor(M[i], (int)cur[i]);
  }
}

void brakeAll() {
  for (int i = 0; i < 4; i++) {
    cur[i] = 0;
    digitalWrite(M[i].in1, HIGH); digitalWrite(M[i].in2, HIGH);
    analogWrite(M[i].pwm, 255);
  }
}

// ---------------------------------------------------------------------
// 5. 測程法
// ---------------------------------------------------------------------
struct Pose { float x, y, th; } pose = {0, 0, 0};
long lastT[4] = {0, 0, 0, 0};
long movedAbs = 0;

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
  pose = {0, 0, 0};
}

void updateOdometry() {
  long t[4]; readTicks(t);
  float d[4];
  movedAbs = 0;
  for (int i = 0; i < 4; i++) {
    long dt = t[i] - lastT[i]; lastT[i] = t[i];
    movedAbs += labs(dt);
    d[i] = dt / TICKS_PER_CM;
  }
  float dx = 0.25f * (d[0] + d[1] + d[2] + d[3]);
  float dy = 0, dth = 0;
  for (int i = 0; i < 4; i++) dy += TS[i] * d[i];
  dy *= 0.25f * STRAFE_SCALE;
  if (canRotate) {
    for (int i = 0; i < 4; i++) dth += rotC[i] * d[i];
    dth = dth / rotDen * YAW_SCALE;
  }
  float mid = pose.th + 0.5f * dth;
  pose.x += dx * cosf(mid) - dy * sinf(mid);
  pose.y += dx * sinf(mid) + dy * cosf(mid);
  pose.th = normA(pose.th + dth);
}

// ---------------------------------------------------------------------
// 6. 路徑佇列（指令用法見 path_config.h）
// ---------------------------------------------------------------------
enum Cmd : uint8_t { C_TURN, C_MOVE, C_CLAW, C_WAIT, C_HOME };
struct Step { Cmd type; float a, b, spd; const char *note; };

const int MAX_STEPS = 24;
Step path[MAX_STEPS];
int  nSteps = 0, idx = 0;
const char *pathTitle = "";

void addStep(Cmd t, float a, float b, float spd, const char *note) {
  if (nSteps < MAX_STEPS) path[nSteps++] = {t, a, b, spd, note};
  else Serial.println("WARN: 路徑步驟過多，多的被忽略（調大 MAX_STEPS）");
}
void insertStep(int at, Step s) {
  if (nSteps >= MAX_STEPS) return;
  for (int i = nSteps; i > at; i--) path[i] = path[i - 1];
  path[at] = s; nSteps++;
}

void title(const char *t) { pathTitle = t; }
void forward(float cm, float spd = DEFAULT_MOVE_SPD, const char *note = "")            { addStep(C_MOVE, cm, 0, spd, note); }
void strafe(float cm, float spd = DEFAULT_MOVE_SPD, const char *note = "")             { addStep(C_MOVE, 0, cm, spd, note); }
void moveXY(float fwdCm, float leftCm, float spd = DEFAULT_MOVE_SPD, const char *note = "") { addStep(C_MOVE, fwdCm, leftCm, spd, note); }
void turn(float deg, float spd = DEFAULT_TURN_SPD, const char *note = "")              { addStep(C_TURN, deg, 0, spd, note); }
void claw(float angle, float holdMs, const char *note = "")                            { addStep(C_CLAW, angle, holdMs, 0, note); }
void waitMs(float ms, const char *note = "")                                             { addStep(C_WAIT, ms, 0, 0, note); }
void goHome(float spd = DEFAULT_MOVE_SPD, const char *note = "回起點")                  { addStep(C_HOME, 0, 0, spd, note); }

// 場地設定檔（時間、路徑）— 要放在上面指令定義之後
#include "path_config.h"

// 開機時列出路徑表，並粗估總時間
float estStep(const Step &s) {
  switch (s.type) {
    case C_MOVE: { float d = hypotf(s.a, s.b);
                   return d / (CM_PER_S_PER_PWM * movePwm(s.spd) * 0.8f) + SETTLE_MS / 1000.0f; }
    case C_TURN: return fabsf(s.a) / (DEG_PER_S_PER_PWM * turnPwm(s.spd) * 0.8f) + SETTLE_MS / 1000.0f;
    case C_CLAW: return s.b / 1000.0f;
    case C_WAIT: return s.a / 1000.0f;
    default:     return 0;   // goHome 依實際位置而定，不計入
  }
}

void printPath(int id) {
  Serial.printf("\n===== 路徑 %d：%s =====\n", id, pathTitle);
  float est = 0;
  for (int i = 0; i < nSteps; i++) {
    const Step &s = path[i];
    switch (s.type) {
      case C_MOVE: Serial.printf(" #%d 移動 前%.0fcm 左%.0fcm  速度%.0f%%(PWM%.0f)", i, s.a, s.b, s.spd, movePwm(s.spd)); break;
      case C_TURN: Serial.printf(" #%d 轉向 %.0f°  速度%.0f%%(PWM%.0f)", i, s.a, s.spd, turnPwm(s.spd)); break;
      case C_CLAW: Serial.printf(" #%d 夾爪 角度%.0f 持續%.0fms", i, s.a, s.b); break;
      case C_WAIT: Serial.printf(" #%d 等待 %.0fms", i, s.a); break;
      case C_HOME: Serial.printf(" #%d 回起點 速度%.0f%%", i, s.spd); break;
    }
    Serial.printf("  | %s\n", s.note);
    est += estStep(s);
  }
  Serial.printf("粗估時間 %.1f 秒（不含 goHome）/ 上限 %.1f 秒\n", est, AUTO_MAX_MS / 1000.0f);
  if (est * 1000.0f > AUTO_MAX_MS) Serial.println("⚠ 粗估超過自動時間上限，後面的步驟可能跑不完");
  Serial.println("=====================================\n");
}

// ---------------------------------------------------------------------
// 7. 自動模式執行器
// ---------------------------------------------------------------------
bool autoMode = false;
unsigned long autoStart = 0, stepStart = 0, lastProgress = 0, settleUntil = 0;
bool  stepInit = false;
float tgtTh = 0, thStart = 0, sx = 0, sy = 0, th0 = 0, ux = 0, uy = 0, mvDist = 0;
int   turnSign = 1;
Servo clawServo;

float tSec(unsigned long now) { return (now - autoStart) / 1000.0f; }

void endAuto(unsigned long now, const char *why) {
  brakeAll();
  autoMode = false;
  Serial.printf("[%5.1fs] 自動結束：%s（已用 %.1f / %.1f 秒）→ 切換手動\n",
                tSec(now), why, tSec(now), AUTO_MAX_MS / 1000.0f);
}

void finishStep(unsigned long now, bool settle) {
  brakeAll();
  idx++; stepInit = false;
  if (settle) settleUntil = now + SETTLE_MS;
}

bool runAuto(unsigned long now) {
  if (idx >= nSteps) return true;
  if (now < settleUntil) return false;

  Step &s = path[idx];

  if (s.type == C_HOME) {   // 展開成：轉回 0° → 平移走回原點（兩步都沿用 goHome 的速度與說明）
    bool needTurn = canRotate && fabsf(pose.th) > ANGLE_TOL;
    bool needMove = hypotf(pose.x, pose.y) >= 3.0f;
    Step mv = {C_MOVE, -pose.x, -pose.y, s.spd, s.note};
    if (needTurn) { s = {C_TURN, -pose.th * RAD2DEG, 0, DEFAULT_TURN_SPD, s.note}; if (needMove) insertStep(idx + 1, mv); }
    else if (needMove) s = mv;
    else idx++;
    return false;
  }

  if (s.type == C_TURN && !canRotate) {
    Serial.println("略過轉向：此底盤無法旋轉（O 型正方形）");
    finishStep(now, false);
    return false;
  }

  if (!stepInit) {
    stepInit = true; stepStart = now; lastProgress = now;
    Serial.printf("[%5.1fs] #%d 開始：%s\n", tSec(now), idx, s.note);
    if (s.type == C_TURN) {
      thStart = pose.th;
      tgtTh = normA(pose.th + s.a * DEG2RAD);
      turnSign = (normA(tgtTh - pose.th) >= 0) ? 1 : -1;
    } else if (s.type == C_MOVE) {
      sx = pose.x; sy = pose.y; th0 = pose.th;
      mvDist = hypotf(s.a, s.b);
      if (mvDist < 0.5f) { finishStep(now, false); return false; }
      ux = s.a / mvDist; uy = s.b / mvDist;
    } else if (s.type == C_CLAW) {
      clawServo.write((int)s.a);
    }
  }

  if (now - stepStart > STEP_TIMEOUT_MS) { endAuto(now, "步驟逾時"); return false; }

  if (s.type == C_CLAW || s.type == C_WAIT) {
    float holdMs = (s.type == C_CLAW) ? s.b : s.a;
    if (now - stepStart >= (unsigned long)holdMs) finishStep(now, false);
    return false;
  }

  if (movedAbs > 2) lastProgress = now;
  if (now - lastProgress > STALL_MS) { endAuto(now, "編碼器沒有計數（卡住或接線錯誤）"); return false; }

  if (s.type == C_TURN) {
    float err = normA(tgtTh - pose.th);
    bool crossed = ((err >= 0) ? 1 : -1) != turnSign;
    if (fabsf(err) <= ANGLE_TOL || crossed) {
      Serial.printf("[%5.1fs] #%d 完成 轉向 目標%.1f° 實際%.1f°\n", tSec(now), idx, s.a, normA(pose.th - thStart) * RAD2DEG);
      finishStep(now, true);
      return false;
    }
    int dir = (err > 0) ? 1 : -1;
    float mag = constrain(fabsf(err) * KP_TURN, MIN_TURN_PWM, turnPwm(s.spd));
    drive(0, 0, dir * mag);
    return false;
  }

  // C_MOVE：位移換回出發時的車體座標，算沿路徑前進量與橫向偏移
  float wx = pose.x - sx, wy = pose.y - sy;
  float c = cosf(th0), sn = sinf(th0);
  float bx =  wx * c + wy * sn;
  float by = -wx * sn + wy * c;
  float prog = bx * ux + by * uy;
  float e    = -bx * uy + by * ux;   // 左偏為正
  if (prog >= mvDist) {
    Serial.printf("[%5.1fs] #%d 完成 移動 目標%.1fcm 實際%.1fcm 橫偏%.1fcm\n", tSec(now), idx, mvDist, prog, e);
    finishStep(now, true);
    return false;
  }

  float remain = mvDist - prog;
  float spd  = fminf(movePwm(s.spd), MIN_MOVE_PWM + remain * RAMP_PER_CM);   // 越接近終點越慢
  float corr = constrain(-KP_CROSS * e, -25.0f, 25.0f);
  float vx = spd * ux - corr * uy;
  float vy = spd * uy + corr * ux;
  float w  = canRotate ? constrain(KP_HEAD * normA(th0 - pose.th), -30.0f, 30.0f) : 0;
  drive(vx, vy, w);
  return false;
}

// ---------------------------------------------------------------------
// 8. 手動遙控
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

int stick(float us) {
  if (us < 500.0f) return 0;
  float d = us - 1500.0f, a = fabsf(d);
  if (a <= 3.0f) return 0;
  int v = (int)((a - 3.0f) * 255.0f / 497.0f);
  return (d > 0) ? min(v, 255) : -min(v, 255);
}

void runManual(unsigned long now) {
  readReceiver(now);
  if (!rxEver || now - lastRxMs > RX_TIMEOUT_MS) {
    drive(0, 0, 0);
    clawServo.write(CLAW_STOP);
    return;
  }
  float vx = stick(rx[CH_FORWARD - 1]);
  float vy = -stick(rx[CH_STRAFE - 1]);
  float w  = -stick(rx[CH_YAW - 1]);
  drive(vx, vy, w);
  clawServo.write(rx[CH_CLAW - 1] > 1700.0f ? CLAW_ON : CLAW_STOP);
}

// ---------------------------------------------------------------------
// 9. setup / loop
// ---------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  initKinematics();

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);
  for (int i = 0; i < 4; i++) {
    pinMode(M[i].pwm, OUTPUT); pinMode(M[i].in1, OUTPUT); pinMode(M[i].in2, OUTPUT);
    analogWriteFrequency(M[i].pwm, 20000);
    setMotor(M[i], 0);
  }

  clawServo.attach(CLAW_SERVO_PIN, 544, 2400);
  clawServo.write(CLAW_STOP);
  ReceiverInput.begin(PPM_PIN);

  if (!canRotate) Serial.println("WARN: 旋轉項 = 0（O 型 + 正方形）。turn 會被略過，也量不到航向。");

  // 等待期間（可撥開關選路徑）
  int pathId = PATH_ID;
  unsigned long t0 = millis();
  if (PATH_SELECT_CH > 0) {
    while (millis() - t0 < START_DELAY_MS) readReceiver(millis());
    float v = rx[(PATH_SELECT_CH > 0 ? PATH_SELECT_CH : 1) - 1];
    if (rxEver && v > 500.0f) pathId = (v < 1300.0f) ? 0 : (v < 1700.0f) ? 1 : 2;
    else Serial.println("沒收到遙控的路徑開關訊號，使用 PATH_ID");
  } else {
    delay(START_DELAY_MS);
  }

  buildPath(pathId);
  printPath(pathId);

  resetOdometry();
  autoStart = millis();
  autoMode = true;
}

void loop() {
  static unsigned long lastTick = 0, lastDbg = 0;
  static float lastX = 0, lastY = 0;
  unsigned long now = millis();
  if (now - lastTick < TICK_MS) return;
  lastTick = now;

  updateOdometry();

  if (autoMode) {
    if (runAuto(now))                         endAuto(now, "路徑完成");
    else if (now - autoStart >= AUTO_MAX_MS)  endAuto(now, "時間到");
  } else {
    runManual(now);
  }

#if ENC_DEBUG
  if (now - lastDbg >= 200) {
    float v = hypotf(pose.x - lastX, pose.y - lastY) / ((now - lastDbg) / 1000.0f);   // 實測速度 cm/s
    lastDbg = now; lastX = pose.x; lastY = pose.y;
    long t[4]; readTicks(t);
    Serial.printf("%s FL:%ld RL:%ld FR:%ld RR:%ld  x:%.1f y:%.1f th:%.1f  v:%.1fcm/s\n",
                  autoMode ? "AUTO" : "MAN ", t[0], t[1], t[2], t[3],
                  pose.x, pose.y, pose.th * RAD2DEG, v);
  }
#endif
}
