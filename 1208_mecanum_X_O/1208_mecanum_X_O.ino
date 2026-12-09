// =====================================================================
// 麥克納姆輪自走車：前 30 秒依路徑自動行駛（測程法）→ 結束後切換遙控手動
// 支援：X 型 / O 型 排列，正方形 / 長方形底盤（改下面三個設定即可）
// 硬體：Teensy 4.x + 2×TB6612 + 4 輪霍爾編碼器 + FS-iA6B (PPM) + 爪舵機
// =====================================================================
#include <Encoder.h>
#include <Servo.h>
#include <PulsePosition.h>
#include <math.h>

#define ENC_DEBUG 1   // 1 = 每 200ms 印出編碼器與位姿；確認完可改 0

// ---------------------------------------------------------------------
// 0. 底盤型式設定 [可修改]
// ---------------------------------------------------------------------
// 1 = 標準排列（左平移時：左前退、右前進、左後進、右後退）
// 0 = 相反排列（左平移時：左前進、右前退、左後退、右後進）
// ⚠ X/O 的叫法會因「看上面的輥子」或「看接地的輥子」而相反，
//    請以上面的「左平移輪向」實測為準，不要靠名稱。
#define MECANUM_STANDARD 1

const float LX_CM = 10.0f;   // 輪心到車體中心：前後方向（軸距 / 2）
const float LY_CM = 17.0f;   // 輪心到車體中心：左右方向（輪距 / 2）；正方形時 LX = LY

// 測程法校正係數（實測後調整；麥輪側移、轉向都會打滑，1.0 只是起點）
const float YAW_SCALE    = 1.0f;
const float STRAFE_SCALE = 1.0f;

// ---------------------------------------------------------------------
// 1. 腳位（與前一版相同）
// ---------------------------------------------------------------------
const int STBY = 6;

struct Motor { uint8_t pwm, in1, in2; int8_t dir; };  // dir：馬達安裝反相修正
// 順序 = FL, RL, FR, RR（與編碼器順序一致）
const Motor M[4] = {
  {  3,  5,  4, +1 },   // 左前 FL
  { 12, 10, 11, -1 },   // 左後 RL
  { 23, 18, 19, +1 },   // 右前 FR
  { 13, 15, 14, -1 }    // 右後 RR
};
// ⚠ 這裡要確保「+PWM = 該輪往車頭方向轉」，請用「架空車子」實測四輪

const int PPM_PIN        = 9;
const int CLAW_SERVO_PIN = 35;
const int CLAW_ON = 180, CLAW_STOP = 90;

Encoder encFL(0, 1), encFR(20, 21), encRL(7, 8), encRR(16, 17);
// 若某輪「前進時計數變負」，把該輪改成 -1
const int8_t S_FL = +1, S_RL = +1, S_FR = +1, S_RR = +1;

// ---------------------------------------------------------------------
// 2. 參數
// ---------------------------------------------------------------------
const unsigned long AUTO_MAX_MS     = 30000UL;
const unsigned long START_DELAY_MS  = 1500UL;
const unsigned long TICK_MS         = 10;
const unsigned long SETTLE_MS       = 150;
const unsigned long STEP_TIMEOUT_MS = 10000;
const unsigned long STALL_MS        = 1000;
const unsigned long RX_TIMEOUT_MS   = 250;

// 遙控通道（FS-iA6B：CH1 右搖桿左右、CH2 右搖桿上下、CH4 左搖桿左右）
const int CH_STRAFE = 1, CH_FORWARD = 2, CH_YAW = 4, CH_CLAW = 7;

const float GEAR_RATIO   = 30.0f;
const float MOTOR_CPR    = 11.0f;
const float TICKS_PER_CM = MOTOR_CPR * 4.0f * GEAR_RATIO / (3.14159265f * 6.5f); // 輪徑 6.5cm

const int   MOVE_PWM    = 115;
const int   MIN_MOVE    = 45;
const int   TURN_PWM    = 100;
const int   MIN_TURN    = 60;
const float KP_TURN     = 120.0f;  // PWM / rad
const float KP_HEAD     = 60.0f;   // 平移時的航向保持：PWM / rad
const float KP_CROSS    = 4.0f;    // 平移時的橫向偏移修正：PWM / cm
const float RAMP_PER_CM = 4.0f;
const float ANGLE_TOL   = 0.05f;   // 約 3°
const int   SLEW        = 15;

const float DEG2RAD = 0.01745329f, RAD2DEG = 57.29578f;

// ---------------------------------------------------------------------
// 3. 麥輪運動學（X / O、正方形 / 長方形都由這裡處理）
//    輪速 u_i = vx + T_i*vy + w * r_i
//    r_i = (-Y_i + T_i*X_i)：該輪對旋轉的貢獻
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
  // O 型 + 正方形：旋轉項為 0，輪子無法讓車原地轉，編碼器也量不到航向
  canRotate = (rotPeak > 1.0f);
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

// vx：前進、vy：向左平移、w：逆時針旋轉（單位都是 PWM；w 表示轉最快那顆輪的 PWM）
void drive(float vx, float vy, float w) {
  if (!canRotate) w = 0;
  float u[4], peak = 0;
  for (int i = 0; i < 4; i++) {
    float r = canRotate ? rotC[i] / rotPeak : 0;
    u[i] = vx + TS[i] * vy + w * r;
    peak = fmaxf(peak, fabsf(u[i]));
  }
  float k = (peak > 255.0f) ? 255.0f / peak : 1.0f;   // 超過上限時等比例縮小，保持方向不變
  for (int i = 0; i < 4; i++) {
    float tgt = u[i] * k;
    cur[i] += constrain(tgt - cur[i], -(float)SLEW, (float)SLEW);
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
// 5. 測程法（四輪各自量測，正向運動學）
// ---------------------------------------------------------------------
struct Pose { float x, y, th; } pose = {0, 0, 0};   // 世界座標 cm, cm, rad（逆時針為正）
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
// 6. 路徑佇列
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

void turn(float deg)                 { addStep(C_TURN, deg); }        // 左轉為正
void forward(float cm)               { addStep(C_MOVE, cm, 0); }      // 負數 = 後退
void strafe(float cm)                { addStep(C_MOVE, 0, cm); }      // 向左為正、向右為負
void moveXY(float fwdCm, float leftCm) { addStep(C_MOVE, fwdCm, leftCm); } // 斜向（車頭方向不變）
void claw(float angle, float holdMs) { addStep(C_CLAW, angle, holdMs); }
void goHome()                        { addStep(C_HOME, 0); }

// [可修改] 前 30 秒的路徑
void buildPath() {
  forward(100);
  strafe(-50);        // 向右平移 50cm
  moveXY(-50, 50);    // 後退 50 並向左 50（斜走，車頭不轉）
  turn(90);           // O 型正方形無法執行（會自動略過）
  goHome();
  // 爪控範例： claw(CLAW_ON, 800);  claw(CLAW_STOP, 0);
}

// ---------------------------------------------------------------------
// 7. 自動模式執行器
// ---------------------------------------------------------------------
bool autoMode = false;
unsigned long autoStart = 0, stepStart = 0, lastProgress = 0, settleUntil = 0;
bool  stepInit = false;
float tgtTh = 0, sx = 0, sy = 0, th0 = 0, ux = 0, uy = 0, mvDist = 0;
int   turnSign = 1;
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

bool runAuto(unsigned long now) {
  if (idx >= nSteps) return true;
  if (now < settleUntil) return false;

  Step &s = path[idx];

  if (s.type == C_HOME) {   // 先把車頭轉回 0°，再用平移走回原點（不需要轉向對準）
    bool needTurn = canRotate && fabsf(pose.th) > ANGLE_TOL;
    bool needMove = hypotf(pose.x, pose.y) >= 3.0f;
    Step mv = {C_MOVE, -pose.x, -pose.y};
    if (needTurn) { s = {C_TURN, -pose.th * RAD2DEG, 0}; if (needMove) insertStep(idx + 1, mv); }
    else if (needMove) s = mv;
    else idx++;
    return false;
  }

  if (s.type == C_TURN && !canRotate) {   // O 型正方形：略過旋轉
    Serial.println("skip TURN: this chassis cannot rotate");
    finishStep(now, false);
    return false;
  }

  if (!stepInit) {
    stepInit = true; stepStart = now; lastProgress = now;
    if (s.type == C_TURN) {
      tgtTh = normA(pose.th + s.a * DEG2RAD);
      turnSign = (normA(tgtTh - pose.th) >= 0) ? 1 : -1;
    } else if (s.type == C_MOVE) {
      sx = pose.x; sy = pose.y; th0 = pose.th;
      mvDist = hypotf(s.a, s.b);
      if (mvDist < 0.5f) { finishStep(now, false); return false; }
      ux = s.a / mvDist; uy = s.b / mvDist;   // 車體座標下的行進方向（x 前、y 左）
    } else if (s.type == C_CLAW) {
      clawServo.write((int)s.a);
    }
  }

  if (now - stepStart > STEP_TIMEOUT_MS) { endAuto("step timeout"); return false; }

  if (s.type == C_CLAW) {
    if (now - stepStart >= (unsigned long)s.b) finishStep(now, false);
    return false;
  }

  if (movedAbs > 2) lastProgress = now;
  if (now - lastProgress > STALL_MS) { endAuto("encoder stalled"); return false; }

  if (s.type == C_TURN) {
    float err = normA(tgtTh - pose.th);
    bool crossed = ((err >= 0) ? 1 : -1) != turnSign;
    if (fabsf(err) <= ANGLE_TOL || crossed) { finishStep(now, true); return false; }
    int dir = (err > 0) ? 1 : -1;
    float mag = constrain(fabsf(err) * KP_TURN, (float)MIN_TURN, (float)TURN_PWM);
    drive(0, 0, dir * mag);
    return false;
  }

  // C_MOVE：把世界座標位移換回「出發時的車體座標」，算沿路徑前進量與橫向偏移
  float wx = pose.x - sx, wy = pose.y - sy;
  float c = cosf(th0), sn = sinf(th0);
  float bx =  wx * c + wy * sn;
  float by = -wx * sn + wy * c;
  float prog = bx * ux + by * uy;
  float e    = -bx * uy + by * ux;     // 偏離路徑（左偏為正）
  if (prog >= mvDist) { finishStep(now, true); return false; }

  float remain = mvDist - prog;
  float spd  = fminf((float)MOVE_PWM, MIN_MOVE + remain * RAMP_PER_CM);
  float corr = constrain(-KP_CROSS * e, -25.0f, 25.0f);          // 往路徑拉回
  float vx = spd * ux - corr * uy;
  float vy = spd * uy + corr * ux;
  float w  = canRotate ? constrain(KP_HEAD * normA(th0 - pose.th), -30.0f, 30.0f) : 0;  // 航向保持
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
  float vx = stick(rx[CH_FORWARD - 1]);          // 右搖桿上下：前後
  float vy = -stick(rx[CH_STRAFE - 1]);          // 右搖桿左右：左右平移（往右推 = 向右）
  float w  = -stick(rx[CH_YAW - 1]);             // 左搖桿左右：旋轉（往右推 = 順時針）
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

  if (!canRotate) Serial.println("WARN: rotation term = 0 (O layout + square). TURN skipped, yaw unmeasurable.");

  buildPath();
  delay(START_DELAY_MS);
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
