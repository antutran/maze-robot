#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>

// ===================== ĐỊNH NGHĨA CÁC TRẠNG THÁI HOẠT ĐỘNG =====================
enum Mode {
  MODE_CENTER_REAR,    // Chỉ 2 cảm biến sau thấy tường
  MODE_CENTER_FRONT,   // Chỉ 2 cảm biến trước thấy tường
  MODE_CENTER_FULL,    // Giữa hai tường
  MODE_LEFT,           // Bám trái
  MODE_RIGHT,          // Bám phải
  MODE_NONE,           // Mất tường hai bên
  MODE_TURN            // Gặp tường trước (ToF) hoặc ngã rẽ
};

// ===================== CẤU HÌNH PHẦN CỨNG =====================
#define IR_LEFT        A3
#define IR_LEFT_F      A2
#define IR_RIGHT_F     A1
#define IR_RIGHT       A0

#define AIN1 PB10
#define AIN2 PB2
#define PWMA PA8
#define BIN1 PB12
#define BIN2 PB13
#define PWMB PA9
// STBY của TB6612FNG nối thẳng lên 3.3 V

#define ENCODER_A PB6
#define ENCODER_B PB7

// ===================== TOF SENSOR =====================
#define TOF_SDA PB9
#define TOF_SCL PB8
Adafruit_VL53L0X tof;

// ===================== BIẾN TOÀN CỤC =====================
volatile long encoderCount = 0;
int lastStateA = 0;
int turnDirection = 0; // 0 = none, 1 = right, -1 = left
bool isTurning = false;  // true khi đang cua, false khi đang chạy PID

// ===================== THÔNG SỐ CƠ BẢN CẦN CHỈNH =====================
const int pwmSpeed = 150;          // Tốc độ di chuyển cơ bản
const float wheelDiameter = 3.3;   // cm
const float wheelBase = 10.0;      // cm (khoảng cách 2 bánh)
const int pulsesPerRev = 700;      // 7 x 100, ngắt đếm cả 2 cạnh nên thực tế là 1400
const float adjustFactor = 1.74;   // Hệ số tinh chỉnh góc quay 90°

const float wheelCircumference = 3.1416 * wheelDiameter;
const float turnCircumference = 3.1416 * wheelBase;
const float distancePerPulse = wheelCircumference / pulsesPerRev;
const float distanceFor90deg = turnCircumference / 4.0;

// ===================== NGƯỠNG CẢM BIẾN =====================
// (12-bit ADC: 0–4095)
const int WALL_TH_REAR = 3000;    // cho IR L, R
const int WALL_TH_FRONT = 2500;   // cho IR LF, RF
const int TOF_STOP = 90;          // mm
const int DESIRED_R  = 270;
const int DESIRED_RF = 298;
const int DESIRED_L  = 259;
const int DESIRED_LF = 318;

// ===================== PID THÔNG SỐ =====================
float Kp = 0.1;
float Kd = 0.2;
float lastError = 0;

// ===================== QUAY GÓC & TIẾN SAU QUAY =====================
const int TURN_SPEED = 100;
const float AFTER_TURN_DIST = 0.38f; // xe đi thật khoảng 20 cm (xem pulsesPerRev)

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);

  pinMode(IR_LEFT, INPUT_ANALOG);
  pinMode(IR_LEFT_F, INPUT_ANALOG);
  pinMode(IR_RIGHT, INPUT_ANALOG);
  pinMode(IR_RIGHT_F, INPUT_ANALOG);

  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  lastStateA = digitalRead(ENCODER_A);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), []() {
    int stateA = digitalRead(ENCODER_A);
    int stateB = digitalRead(ENCODER_B);
    if (stateA != lastStateA) {
      if (stateB != stateA) encoderCount++;
      else encoderCount--;
    }
    lastStateA = stateA;
  }, CHANGE);

  // ====== Khởi tạo ToF ======
  Wire.setSDA(TOF_SDA);
  Wire.setSCL(TOF_SCL);
  Wire.begin();
  Wire.setClock(100000);
  if (!tof.begin(0x29, false, &Wire)) {
    Serial.println("Không tìm thấy VL53L0X!");
  } else {
    tof.configSensor(Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);
    tof.startRangeContinuous();
    Serial.println("VL53L0X sẵn sàng");
  }

  delay(1000);
  Serial.println("=== ROBOT WALL FOLLOWER INIT DONE ===");
}

// ===================== CẤU TRÚC DỮ LIỆU =====================
struct SensorData {
  int L, LF, R, RF;   // 4 cảm biến IR
  int tof;            // Khoảng cách ToF (mm)
  bool wallLeft, wallRight, wallFront;
};
SensorData sensors;

// ===================== HÀM ĐỌC CẢM BIẾN =====================
void readSensors() {
  // Luôn đọc ToF trước
  sensors.tof = tof.readRange();   // Đọc giá trị ToF tức thời
  if (sensors.tof == 0) sensors.tof = 350;  // nếu lỗi, gán tạm 350

  // Nếu đang quay thì bỏ qua IR để tránh nhiễu
  if (isTurning) {
    sensors.L = sensors.LF = sensors.R = sensors.RF = 9999;
    sensors.wallLeft = sensors.wallRight = false;
    sensors.wallFront = (sensors.tof < TOF_STOP);
    return;
  }

  // --- Phần này chỉ đọc khi KHÔNG quay ---
  sensors.L  = analogRead(IR_LEFT);
  sensors.LF = analogRead(IR_LEFT_F);
  sensors.R  = analogRead(IR_RIGHT);
  sensors.RF = analogRead(IR_RIGHT_F);

  sensors.LF *= 0.8;
  sensors.RF *= 0.8;

  sensors.wallLeft  = (sensors.L  < WALL_TH_REAR && sensors.LF < WALL_TH_FRONT);
  sensors.wallRight = (sensors.R  < WALL_TH_REAR && sensors.RF < WALL_TH_FRONT);
  sensors.wallFront = (sensors.tof < TOF_STOP);
}

Mode determineMode() {
  // ===== Nếu có vật cản trước bằng ToF =====
  if (sensors.wallFront) return MODE_TURN;

  // ===== Kiểm tra trạng thái từng cảm biến =====
  bool L_lost  = (sensors.L  > WALL_TH_REAR);
  bool LF_lost = (sensors.LF > WALL_TH_FRONT);
  bool R_lost  = (sensors.R  > WALL_TH_REAR);
  bool RF_lost = (sensors.RF > WALL_TH_FRONT);

  // ===== Các chế độ trung tâm =====
  if (!L_lost && !LF_lost && !R_lost && !RF_lost)
    return MODE_CENTER_FULL;

  if (!L_lost && !R_lost && LF_lost && RF_lost)
    return MODE_CENTER_REAR;

  if (L_lost && R_lost && !LF_lost && !RF_lost)
    return MODE_CENTER_FRONT;

  // ===== Các chế độ bám tường =====
  // Mất phải trên (RF) nhưng các cảm biến khác còn
  if (RF_lost && !R_lost && !L_lost && !LF_lost)
    return MODE_LEFT;

  // Mất trái trên (LF) nhưng các cảm biến khác còn
  if (LF_lost && !L_lost && !R_lost && !RF_lost)
    return MODE_RIGHT;

  // ===== Các chế độ rẽ =====
  // 2 cảm biến phải mất, 2 cảm biến trái không mất
  if (R_lost && RF_lost && !L_lost && !LF_lost) {
    turnDirection = 1;   // rẽ phải
    return MODE_TURN;
  }

  // 2 cảm biến trái mất, 2 cảm biến phải không mất
  if (L_lost && LF_lost && !R_lost && !RF_lost) {
    turnDirection = -1;  // rẽ trái
    return MODE_TURN;
  }

  // ===== Mặc định nếu không rơi vào trường hợp nào =====
  return MODE_NONE;
}

// ===================== PID ĐIỀU KHIỂN =====================
float computePID(Mode mode) {
  float error = 0;

  switch (mode) {
    case MODE_CENTER_REAR:
      error = ((sensors.L) - (sensors.R)) / 2.0;
      break;
    
    case MODE_CENTER_FRONT:
      error = ((sensors.LF) - (sensors.RF)) / 2.0;
      break;

    case MODE_CENTER_FULL:
      // Giữ giữa 2 tường (4 cảm biến)
      error = ((sensors.L + sensors.LF) - (sensors.R + sensors.RF)) / 2.0;
      break;

    case MODE_LEFT:
      // Bám tường trái
      error = ((DESIRED_L - sensors.L) * 0.5f) + ((DESIRED_LF - sensors.LF) * 0.5f);
      error += 0.5f * (sensors.LF - sensors.L);
      break;

    case MODE_RIGHT:
      // Bám tường phải
      error = ((- sensors.R + DESIRED_R) * 0.5f) + ((-sensors.RF + DESIRED_RF) * 0.5f);
      error += 0.5f * (sensors.RF - sensors.R);
      break;

    case MODE_NONE:
      error = 0;  // đi thẳng
      break;

    default:
      break;
  }

  // Chỉ dùng P và D
  float derivative = error - lastError;
  lastError = error;
  float correction = Kp * error + Kd * derivative;

  correction = constrain(correction, -100, 100);
  return correction;
}

// ===================== HÀM ĐIỀU KHIỂN MOTOR =====================
void setMotorLeft(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    analogWrite(PWMA, speed);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    analogWrite(PWMA, -speed);
  }
}

void setMotorRight(int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
    analogWrite(PWMB, speed);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
    analogWrite(PWMB, -speed);
  }
}

void stopHard() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
  delay(100);
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
}

// ===================== HÀM QUAY TẠI CHỖ BẰNG ENCODER PHẢI =====================
void rotateDegrees(float degrees, int dir) {
  encoderCount = 0;
  long target = (long)((distanceFor90deg / distancePerPulse) * adjustFactor * (degrees / 90.0));

  Serial.print("[TURN] ");
  Serial.print((dir > 0) ? "RIGHT" : "LEFT");
  Serial.print(" ");
  Serial.print(degrees);
  Serial.println("°");

  // hai bánh ngược chiều
  if (dir > 0) { // quay phải
    digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH);
  } else { // quay trái
    digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH);
    digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  }
  analogWrite(PWMA, TURN_SPEED);
  analogWrite(PWMB, TURN_SPEED);

  while (abs(encoderCount) < target) {
    // chờ đủ góc quay
  }

  stopHard();
}

// ===================== LOGIC XỬ LÝ KHI CẦN QUẸO (ToF hoặc ngã rẽ) =====================
void handleTurnByToF() {
  stopHard();
  Serial.println("\n[ACTION] STOP, preparing to turn");

  // Đọc lại cảm biến
  readSensors();
  bool leftFree  = (sensors.L > WALL_TH_REAR);
  bool rightFree = (sensors.R > WALL_TH_REAR);

  // ====== 1. Ưu tiên xử lý ngã rẽ theo turnDirection ======
  if (turnDirection == 1) {
    Serial.println("[ACTION] Right side open, turn RIGHT");
    rotateDegrees(90, 1);  // quay phải
    turnDirection = 0;     // reset
  } 
  else if (turnDirection == -1) {
    Serial.println("[ACTION] Left side open, turn LEFT");
    rotateDegrees(90, -1); // quay trái
    turnDirection = 0;     // reset
  } 
  else {
    // ====== 2. Nếu không có turnDirection (xử lý vật cản bằng ToF) ======
    if (sensors.wallFront) {
      Serial.println("[ACTION] Obstacle detected by ToF");

      if (leftFree && !rightFree) {
        Serial.println("[ACTION] Turn LEFT (right blocked)");
        rotateDegrees(90, -1);
      } 
      else if (!leftFree && rightFree) {
        Serial.println("[ACTION] Turn RIGHT (left blocked)");
        rotateDegrees(90, 1);
      } 
      else if (leftFree && rightFree) {
        Serial.println("[ACTION] Both sides free, prefer RIGHT");
        rotateDegrees(90, 1);
      } 
      else {
        Serial.println("[ACTION] Both sides blocked, U-TURN");
        rotateDegrees(200, 1);
      }
    }
  }

  // ====== 3. Sau khi quay xong thì tiến thẳng ra khỏi ngã (có kiểm tra ToF) ======
  Serial.println("[ACTION] Moving forward after turn");

  encoderCount = 0;
  long targetPulses = (long)((AFTER_TURN_DIST * 100.0) / distancePerPulse); // khoảng tiến cm -> pulse

  // Cài đặt 2 bánh tiến
  digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  analogWrite(PWMA, pwmSpeed);
  analogWrite(PWMB, pwmSpeed);

  while (abs(encoderCount) < targetPulses) {
    // Đọc ToF trong khi tiến
    sensors.tof = tof.readRange();
    if (sensors.tof == 0) sensors.tof = 350;  // tránh lỗi đọc

    // Nếu phát hiện tường gần hơn 90mm thì dừng ngay
    if (sensors.tof <= TOF_STOP) {
      Serial.println("[SAFETY] ToF <= 90mm, force stop");
      stopHard();
      break;
    }

    delay(5);  // tránh đọc quá nhanh
  }

  // Dừng cứng sau khi đạt quãng đường hoặc gặp tường
  stopHard();
  delay(300);
  Serial.println("[ACTION] Turn + forward complete.\n");
}

// ===================== LOOP CHÍNH =====================
void loop() {
  readSensors();
  Mode mode = determineMode();

  if (mode == MODE_TURN) {
    handleTurnByToF();
    delay(300);
    return; // bỏ qua PID khi đang xử lý ToF
  }

  float correction = computePID(mode);
  int speedL = (pwmSpeed - correction);
  int speedR = pwmSpeed + correction;

  setMotorLeft(speedL);
  setMotorRight(speedR);

  Serial.print("[MODE] ");
  if (mode == MODE_CENTER_FULL) Serial.print("CENTER_FULL");
  else if (mode== MODE_CENTER_REAR) Serial.print("CENTER_REAR");
  else if (mode== MODE_CENTER_FRONT) Serial.print("CENTER_FRONT");
  else if (mode == MODE_LEFT) Serial.print("LEFT");
  else if (mode == MODE_RIGHT) Serial.print("RIGHT");
  else if (mode == MODE_NONE) Serial.print("STRAIGHT");
  Serial.print(" | Corr="); Serial.print(correction);
  Serial.print(" | Lspeed="); Serial.print(speedL);
  Serial.print(" | Rspeed="); Serial.println(speedR);

  delay(30);
}
