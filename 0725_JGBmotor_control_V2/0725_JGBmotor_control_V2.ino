#include <PulsePosition.h>
#include <Servo.h>

/*
  Teensy 4.1 + FS-iA6B PPM + 4x TB6612FNG motor channels
  改版：CH2 控制前後，CH1 控制麥克納姆輪左右橫移（不再用來原地轉向）
  CH7 控制 MG996R（保留原本功能）

  腳位依照使用者提供的 0725_JGBmotor_control.ino 與 Excel 接線表。

  重要：
  1. 測試時車輪架空。
  2. TB6612 VM 接馬達電源，VCC 接 Teensy 3.3V，GND 共地。
  3. 左右 TB6612 的 STBY 都接 Teensy Pin 6。
  4. 麥克納姆輪的滾輪排列方向、馬達線極性會影響橫移方向；
     若方向相反，使用下方 STRAFE_SIGN / wheel polarity 設定修正。
*/

PulsePositionInput ReceiverInput(RISING);
Servo mg996Servo;

const int PPM_PIN = 9;
const int SERVO_PIN = 35;
const int STBY = 6;

// 左前輪：TB6612 A 通道
const int LF_PWM = 3;
const int LF_IN1 = 5;   // AIN1
const int LF_IN2 = 4;   // AIN2

// 左後輪：TB6612 B 通道
const int LR_PWM = 12;
const int LR_IN1 = 10;  // BIN1
const int LR_IN2 = 11;  // BIN2

// 右前輪：TB6612 B 通道
const int RF_PWM = 22;
const int RF_IN1 = 18;  // BIN1
const int RF_IN2 = 19;  // BIN2

// 右後輪：TB6612 A 通道
const int RR_PWM = 13;
const int RR_IN1 = 15;  // AIN1
const int RR_IN2 = 14;  // AIN2

const int CHANNELS = 10;
float ReceiverValue[CHANNELS] = {0};

const int CENTER_US = 1500;
const int DEADZONE_US = 35;
const unsigned long SIGNAL_TIMEOUT_MS = 500;
const unsigned long PRINT_INTERVAL_MS = 150;

const int MAX_PWM = 200;          // 初次整車測試先限制輸出，確認後可改 255
const int MIN_VALID_US = 900;
const int MAX_VALID_US = 2100;

// CH1 正值時的橫移方向；若搖桿向右但車向左，將 +1 改成 -1
const int STRAFE_SIGN = 1;

// 保留原始 0725 程式的左右後輪電氣反相修正
const int LF_SIGN = 1;
const int LR_SIGN = -1;
const int RF_SIGN = 1;
const int RR_SIGN = -1;

unsigned long lastFrameTime = 0;
unsigned long lastPrintTime = 0;
bool havePPMFrame = false;

int channelToPwm(float us) {
  if (us < MIN_VALID_US || us > MAX_VALID_US) return 0;

  float delta = us - CENTER_US;
  if (abs((int)delta) <= DEADZONE_US) return 0;

  // 將死區以外的有效範圍線性映射至 -MAX_PWM ~ MAX_PWM
  if (delta > 0) {
    return (int)((delta - DEADZONE_US) * MAX_PWM /
                 (500.0 - DEADZONE_US));
  } else {
    return (int)((delta + DEADZONE_US) * MAX_PWM /
                 (500.0 - DEADZONE_US));
  }
}

void stopMotor(int pwmPin, int in1, int in2) {
  analogWrite(pwmPin, 0);
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
}

void driveMotor(int pwmPin, int in1, int in2, int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwmPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwmPin, -pwm);
  } else {
    stopMotor(pwmPin, in1, in2);
  }
}

void stopAllMotors() {
  stopMotor(LF_PWM, LF_IN1, LF_IN2);
  stopMotor(LR_PWM, LR_IN1, LR_IN2);
  stopMotor(RF_PWM, RF_IN1, RF_IN2);
  stopMotor(RR_PWM, RR_IN1, RR_IN2);
}

void setup() {
  Serial.begin(115200);

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);  // 初始化期間先保持待機

  pinMode(LF_PWM, OUTPUT); pinMode(LF_IN1, OUTPUT); pinMode(LF_IN2, OUTPUT);
  pinMode(LR_PWM, OUTPUT); pinMode(LR_IN1, OUTPUT); pinMode(LR_IN2, OUTPUT);
  pinMode(RF_PWM, OUTPUT); pinMode(RF_IN1, OUTPUT); pinMode(RF_IN2, OUTPUT);
  pinMode(RR_PWM, OUTPUT); pinMode(RR_IN1, OUTPUT); pinMode(RR_IN2, OUTPUT);

  analogWriteResolution(8);
  analogWriteFrequency(LF_PWM, 20000);
  analogWriteFrequency(LR_PWM, 20000);
  analogWriteFrequency(RF_PWM, 20000);
  analogWriteFrequency(RR_PWM, 20000);

  stopAllMotors();

  mg996Servo.attach(SERVO_PIN, 544, 2400);
  mg996Servo.write(90);

  ReceiverInput.begin(PPM_PIN);

  delay(300);
  digitalWrite(STBY, HIGH);

  Serial.println("Mecanum drive ready: CH2=forward/back, CH1=strafe");
}

void loop() {
  int channelCount = ReceiverInput.available();

  if (channelCount > 0) {
    int count = min(channelCount, CHANNELS);
    for (int i = 1; i <= count; i++) {
      ReceiverValue[i - 1] = ReceiverInput.read(i);
    }
    lastFrameTime = millis();
    havePPMFrame = true;
  }

  // 訊號未曾收到或超時：立即停止，避免沿用舊油門
  if (!havePPMFrame || millis() - lastFrameTime > SIGNAL_TIMEOUT_MS) {
    stopAllMotors();
    mg996Servo.write(90);
    if (millis() - lastPrintTime >= PRINT_INTERVAL_MS) {
      lastPrintTime = millis();
      Serial.println("PPM LOST - motors stopped");
    }
    return;
  }

  float ch1 = ReceiverValue[0];  // 左右搖桿：現在改為左右橫移
  float ch2 = ReceiverValue[1];  // 前後搖桿：前進/後退
  float ch7 = ReceiverValue[6];  // SwC / CH7

  // 無效通道值保護
  if (ch1 < MIN_VALID_US || ch1 > MAX_VALID_US) ch1 = CENTER_US;
  if (ch2 < MIN_VALID_US || ch2 > MAX_VALID_US) ch2 = CENTER_US;

  // MG996R：沿用原本 CH7 開關邏輯
  if (ch7 > 1700) {
    mg996Servo.write(180);
  } else {
    mg996Servo.write(90);
  }

  int forward = channelToPwm(ch2);
  int strafe = channelToPwm(ch1) * STRAFE_SIGN;

  // 麥克納姆 X 型配置混控（無旋轉指令）：
  // 左前 = 前後 + 橫移
  // 右前 = 前後 - 橫移
  // 左後 = 前後 - 橫移
  // 右後 = 前後 + 橫移
  int lf = forward + strafe;
  int rf = forward - strafe;
  int lr = forward - strafe;
  int rr = forward + strafe;

  // 比例縮放，避免合成後超過 PWM 上限而失去方向比例
  int peak = max(max(abs(lf), abs(rf)), max(abs(lr), abs(rr)));
  if (peak > MAX_PWM) {
    lf = lf * MAX_PWM / peak;
    rf = rf * MAX_PWM / peak;
    lr = lr * MAX_PWM / peak;
    rr = rr * MAX_PWM / peak;
  }

  // 套用原始程式的後輪反相修正
  driveMotor(LF_PWM, LF_IN1, LF_IN2, lf * LF_SIGN);
  driveMotor(LR_PWM, LR_IN1, LR_IN2, lr * LR_SIGN);
  driveMotor(RF_PWM, RF_IN1, RF_IN2, rf * RF_SIGN);
  driveMotor(RR_PWM, RR_IN1, RR_IN2, rr * RR_SIGN);

  if (millis() - lastPrintTime >= PRINT_INTERVAL_MS) {
    lastPrintTime = millis();
    Serial.print("F:"); Serial.print(forward);
    Serial.print(" S:"); Serial.print(strafe);
    Serial.print(" | LF:"); Serial.print(lf);
    Serial.print(" RF:"); Serial.print(rf);
    Serial.print(" LR:"); Serial.print(lr);
    Serial.print(" RR:"); Serial.println(rr);
  }
}
