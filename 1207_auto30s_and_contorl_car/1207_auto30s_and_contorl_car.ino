#include <Encoder.h>
#include <Servo.h>
#include <PulsePosition.h>
#include <math.h>

// ==========================================
// 1. 腳位設定（依四輪 TB6612、四編碼器、PPM 與非 0~13 爪控）
// [可修改] 請依實際接線核對
// ==========================================
const int STBY = 6;

const int LF_PWMA = 3,  LF_AIN2 = 4,  LF_AIN1 = 5;
const int LR_BIN1 = 10, LR_BIN2 = 11, LR_PWMB = 12;
const int RF_PWMB = 23, RF_BIN2 = 19, RF_BIN1 = 18;
const int RR_PWMA = 13, RR_AIN1 = 15, RR_AIN2 = 14;

const int PPM_PIN = 9;        // [可修改] PPM 訊號腳位（若與其他腳位衝突可改其他閒置腳）
const int CLAW_SERVO_PIN = 29; // [可修改] 爪控舵機腳位（避開 0~13，改用 29）

// 四顆霍爾編碼器：前左(0,1)、前右(20,21)、後左(7,8)、後右(16,17)
// [可修改] 若某輪前進計數變負值，可將該顆兩腳對調
Encoder encFL(0, 1);
Encoder encFR(20, 21);
Encoder encRL(7, 8);
Encoder encRR(16, 17);

Servo clawServo;
PulsePositionInput ReceiverInput(RISING);
float ReceiverValue[10] = {0};

// ==========================================
// 2. 模式時間與遙控通道設定
// [可修改] AUTO_DURATION_MS 設定自動移動毫秒數（30000UL = 30 秒）
// ==========================================
const unsigned long AUTO_DURATION_MS = 30000UL;
const int CH_STEER    = 1; // 通道 1: 左右轉向
const int CH_THROTTLE = 2; // 通道 2: 前後油門
const int CH_CLAW     = 7; // 通道 7: 爪控開關

// ==========================================
// 3. 車體幾何與控制參數
// [可修改] 依實際輪徑、左右輪距、減速比與 PWM 調整
// ==========================================
const float GEAR_RATIO = 30.0f;
const float MOTOR_CPR = 11.0f;
const float TICKS_PER_REV = MOTOR_CPR * 4.0f * GEAR_RATIO;
const float WHEEL_DIAMETER_CM = 6.5f;
const float TICKS_PER_CM = TICKS_PER_REV / (3.14159265f * WHEEL_DIAMETER_CM);
const float WHEEL_TRACK_CM = 34.0f; // [可修改] 左右輪中心距 (cm)

const int MOVE_PWM = 115;
const int TURN_PWM = 95;
const int MIN_PWM = 45;
const float KP_SYNC = 0.25f;
const float KP_TURN = 80.0f;
const float ANGLE_TOL_RAD = 0.035f;

// ==========================================
// 4. 測程法與精簡指令佇列
// ==========================================
struct Pose2D { float x, y, theta; };
Pose2D pose = {0.0f, 0.0f, 0.0f};

long prevFL = 0, prevFR = 0, prevRL = 0, prevRR = 0;
unsigned long startMs = 0;
unsigned long lastOdomMs = 0;
bool autoMode = true;

enum CmdType { CMD_TURN, CMD_MOVE, CMD_BACK, CMD_CLAW };
struct StepCmd { CmdType type; float val; };

const int MAX_STEPS = 16;
StepCmd queue[MAX_STEPS];
int stepCount = 0, stepIdx = 0;
bool stepInit = false;
float targetTheta = 0.0f;
long legStartL = 0, legStartR = 0, targetTicks = 0;

float normAngle(float a) {
  while (a > 3.14159265f) a -= 6.2831853f;
  while (a < -3.14159265f) a += 6.2831853f;
  return a;
}

// 單顆馬達控制（0 採 LOW/LOW 釋放）
void driveMotor(int pinPWM, int pinIN1, int pinIN2, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    digitalWrite(pinIN1, HIGH); digitalWrite(pinIN2, LOW); analogWrite(pinPWM, pwm);
  } else if (pwm < 0) {
    digitalWrite(pinIN1, LOW);  digitalWrite(pinIN2, HIGH); analogWrite(pinPWM, -pwm);
  } else {
    digitalWrite(pinIN1, LOW);  digitalWrite(pinIN2, LOW); analogWrite(pinPWM, 0);
  }
}

// 四輪差速輸出（依既有設定：左前正向、左後反相；右前正向、右後反相）
void driveFourWheels(int leftSpd, int rightSpd) {
  leftSpd = constrain(leftSpd, -255, 255);
  rightSpd = constrain(rightSpd, -255, 255);

  driveMotor(LF_PWMA, LF_AIN1, LF_AIN2, leftSpd);
  driveMotor(LR_PWMB, LR_BIN1, LR_BIN2, -leftSpd);

  driveMotor(RF_PWMB, RF_BIN1, RF_BIN2, rightSpd);
  driveMotor(RR_PWMA, RR_AIN1, RR_AIN2, -rightSpd);
}

void stopAll() {
  driveFourWheels(0, 0);
}

void setClawActive(bool active) {
  clawServo.write(active ? 180 : 90);
}

// 取得左右側平均編碼器計數
long getLeftAvgTicks()  { return (encFL.read() + encRL.read()) / 2; }
long getRightAvgTicks() { return (encFR.read() + encRR.read()) / 2; }

void updateOdometry() {
  long curFL = encFL.read(), curFR = encFR.read();
  long curRL = encRL.read(), curRR = encRR.read();

  float dFL = (float)(curFL - prevFL) / TICKS_PER_CM;
  float dRL = (float)(curRL - prevRL) / TICKS_PER_CM;
  float dFR = (float)(curFR - prevFR) / TICKS_PER_CM;
  float dRR = (float)(curRR - prevRR) / TICKS_PER_CM;

  prevFL = curFL; prevRL = curRL;
  prevFR = curFR; prevRR = curRR;

  float dLeft = 0.5f * (dFL + dRL);
  float dRight = 0.5f * (dFR + dRR);
  float dCenter = 0.5f * (dLeft + dRight);
  float dTheta = (dRight - dLeft) / WHEEL_TRACK_CM;
  float midTheta = pose.theta + 0.5f * dTheta;

  pose.x += dCenter * cosf(midTheta);
  pose.y += dCenter * sinf(midTheta);
  pose.theta = normAngle(pose.theta + dTheta);
}

// --- 可重複使用的動作函式 ---
void addCmd(CmdType t, float v) { if (stepCount < MAX_STEPS) queue[stepCount++] = {t, v}; }
void turnLeft(float deg = 90.0f)       { addCmd(CMD_TURN, fabsf(deg) * 0.01745329f); }
void turnRight(float deg = 90.0f)      { addCmd(CMD_TURN, -fabsf(deg) * 0.01745329f); }
void moveForward(float cm)             { addCmd(CMD_MOVE, fabsf(cm)); }
void moveBackward(float cm)            { addCmd(CMD_BACK, fabsf(cm)); }
void moveDiagonal(float deg, float cm) { addCmd(CMD_TURN, deg * 0.01745329f); addCmd(CMD_MOVE, fabsf(cm)); }
void queueClaw(bool active)            { addCmd(CMD_CLAW, active ? 1.0f : 0.0f); }

void returnToOrigin() {
  float ang = atan2f(-pose.y, -pose.x);
  addCmd(CMD_TURN, normAngle(ang - pose.theta));
  addCmd(CMD_MOVE, hypotf(pose.x, pose.y));
}

void setupAutoPath() {
  pose = {0.0f, 0.0f, 0.0f};
  prevFL = encFL.read(); prevRL = encRL.read();
  prevFR = encFR.read(); prevRR = encRR.read();
  stepCount = 0; stepIdx = 0; stepInit = false;

  // [可修改] 寫入前 30 秒內要執行的路徑與爪控
  turnLeft(90.0f);
  moveForward(100.0f);
  turnRight(90.0f);
  moveForward(100.0f);
  moveDiagonal(-45.0f, 100.0f);
  returnToOrigin();

  startMs = millis();
  autoMode = true;
}

void runAutoStep() {
  if (stepIdx >= stepCount) {
    stopAll();
    return;
  }

  StepCmd cmd = queue[stepIdx];
  if (cmd.type == CMD_CLAW) {
    setClawActive(cmd.val > 0.5f);
    stepIdx++; stepInit = false;
    return;
  }

  if (cmd.type == CMD_TURN) {
    if (!stepInit) { targetTheta = normAngle(pose.theta + cmd.val); stepInit = true; }
    float err = normAngle(targetTheta - pose.theta);
    if (fabsf(err) <= ANGLE_TOL_RAD) { stopAll(); stepIdx++; stepInit = false; return; }
    int dir = (err > 0.0f) ? 1 : -1;
    int mag = (int)constrain(fabsf(err) * KP_TURN, MIN_PWM, TURN_PWM);
    driveFourWheels(-dir * mag, dir * mag);
    return;
  }

  if (cmd.type == CMD_MOVE || cmd.type == CMD_BACK) {
    if (!stepInit) {
      legStartL = getLeftAvgTicks();
      legStartR = getRightAvgTicks();
      targetTicks = labs((long)(cmd.val * TICKS_PER_CM));
      stepInit = true;
    }
    long mL = labs(getLeftAvgTicks() - legStartL);
    long mR = labs(getRightAvgTicks() - legStartR);
    if (((mL + mR) / 2) >= targetTicks) { stopAll(); stepIdx++; stepInit = false; return; }
    int dir = (cmd.type == CMD_BACK) ? -1 : 1;
    int corr = (int)((mL - mR) * KP_SYNC);
    driveFourWheels(constrain(MOVE_PWM - corr, MIN_PWM, 255) * dir,
                     constrain(MOVE_PWM + corr, MIN_PWM, 255) * dir);
  }
}

void readReceiver() {
  int chCount = ReceiverInput.available();
  if (chCount > 0) {
    int n = min(chCount, 10);
    for (int i = 1; i <= n; i++) {
      ReceiverValue[i - 1] = ReceiverInput.read(i);
    }
  }
}

void runManualRC() {
  readReceiver();
  float ch1Steer = ReceiverValue[CH_STEER - 1];
  float ch2Throt = ReceiverValue[CH_THROTTLE - 1];
  float ch7Servo = ReceiverValue[CH_CLAW - 1];

  if (ch1Steer < 500.0f) ch1Steer = 1500.0f;
  if (ch2Throt < 500.0f) ch2Throt = 1500.0f;

  setClawActive(ch7Servo > 1700.0f);

  int throttlePWM = 0;
  int steeringPWM = 0;

  if (ch2Throt > 1501.0f) {
    throttlePWM = map((int)ch2Throt, 1502, 2000, 0, 255);
  } else if (ch2Throt < 1498.0f) {
    throttlePWM = map((int)ch2Throt, 1497, 1000, 0, -255);
  }

  if (ch1Steer > 1501.0f) {
    steeringPWM = map((int)ch1Steer, 1502, 2000, 0, 255);
  } else if (ch1Steer < 1498.0f) {
    steeringPWM = map((int)ch1Steer, 1497, 1000, 0, -255);
  }

  driveFourWheels(throttlePWM + steeringPWM, throttlePWM - steeringPWM);
}

void setup() {
  clawServo.attach(CLAW_SERVO_PIN, 544, 2400);
  setClawActive(false);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  pinMode(LF_PWMA, OUTPUT); pinMode(LF_AIN1, OUTPUT); pinMode(LF_AIN2, OUTPUT);
  pinMode(LR_PWMB, OUTPUT); pinMode(LR_BIN1, OUTPUT); pinMode(LR_BIN2, OUTPUT);
  pinMode(RF_PWMB, OUTPUT); pinMode(RF_BIN1, OUTPUT); pinMode(RF_BIN2, OUTPUT);
  pinMode(RR_PWMA, OUTPUT); pinMode(RR_AIN1, OUTPUT); pinMode(RR_AIN2, OUTPUT);

  analogWriteFrequency(LF_PWMA, 20000);
  analogWriteFrequency(LR_PWMB, 20000);
  analogWriteFrequency(RF_PWMB, 20000);
  analogWriteFrequency(RR_PWMA, 20000);

  stopAll();
  ReceiverInput.begin(PPM_PIN);
  setupAutoPath();
}

void loop() {
  unsigned long now = millis();

  if (autoMode && (now - startMs >= AUTO_DURATION_MS)) {
    autoMode = false;
    stopAll();
  }

  if (autoMode) {
    if (now - lastOdomMs >= 50) {
      lastOdomMs = now;
      updateOdometry();
    }
    runAutoStep();
  } else {
    runManualRC();
  }
}
