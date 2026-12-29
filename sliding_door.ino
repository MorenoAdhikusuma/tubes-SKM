// ===== Pin =====
const int ENC_A = 2;       // encoder channel A (interrupt)
const int ENC_B = 3;       // tidak dipakai untuk arah
const int IR_PIN = 4;      // sensor IR OUT

const int AIN1 = 7;        // TB6612 AIN1
const int AIN2 = 8;        // TB6612 AIN2
const int PWMA = 9;        // TB6612 PWMA

// ===== Pengaturan =====
const int  SPEED_OPEN  = 220;            // kecepatan dasar buka (0-255)
const int  SPEED_CLOSE = 200;            // kecepatan dasar tutup (0-255)
const unsigned long OPEN_MS  = 8000;     // durasi membuka (ms)
const unsigned long CLOSE_MS = 8000;     // durasi menutup (ms)
const unsigned long HOLD_MS  = 3000;     // tahan terbuka (ms)

// ===== Pengaturan PID =====
const bool  PID_AKTIF      = true;       // false = PWM tetap seperti sebelumnya
const float Kp = 2.0;                    // proporsional
const float Ki = 0.5;                    // integral
const float Kd = 0.0;                    // derivatif (biasanya 0 untuk encoder ini)
const float SETPOINT_PULSA = 20;         // target pulsa per sampel (hasil kalibrasi)
const unsigned long PID_SAMPLE_MS = 100; // periode sampling PID (ms)
const float PID_KOREKSI_MAX = 100;       // batas koreksi PWM (+/-)

// ===== Variabel =====
volatile long encCount = 0;              // posisi, hanya untuk pemantauan
volatile unsigned long edgeCount = 0;    // pulsa mentah
volatile int motorDir = 0;               // +1 buka, -1 tutup, 0 diam

enum DoorState { CLOSED, OPENING, OPENED, CLOSING };
DoorState state = CLOSED;
const char* namaState[] = {"CLOSED", "OPENING", "OPENED", "CLOSING"};

unsigned long holdStart = 0;
unsigned long stateStart = 0;

// Variabel PID
float pidI = 0;                 // suku integral (sudah dikali Ki)
float pidErrorLama = 0;
float pidKoreksi = 0;           // keluaran PID, ditambahkan ke PWM dasar
float kecepatanUkur = 0;        // pulsa per sampel (hasil pengukuran)
unsigned long edgeSampelLalu = 0;
unsigned long pidWaktuLalu = 0;

// ===== Interrupt encoder =====
void encoderISR() {
  edgeCount++;
  encCount += motorDir;
}

long bacaPos() {
  noInterrupts();
  long p = encCount;
  interrupts();
  return p;
}

unsigned long bacaEdge() {
  noInterrupts();
  unsigned long e = edgeCount;
  interrupts();
  return e;
}

// ===== Reset PID =====
void resetPID() {
  pidI = 0;
  pidErrorLama = 0;
  pidKoreksi = 0;
  kecepatanUkur = 0;
  edgeSampelLalu = bacaEdge();
  pidWaktuLalu = millis();
}

// ===== Hitung PID tiap PID_SAMPLE_MS =====
void updatePID() {
  unsigned long sekarang = millis();
  if (sekarang - pidWaktuLalu < PID_SAMPLE_MS) return;

  float dt = (sekarang - pidWaktuLalu) / 1000.0;
  pidWaktuLalu = sekarang;

  unsigned long edgeSekarang = bacaEdge();
  kecepatanUkur = edgeSekarang - edgeSampelLalu;   // aman saat overflow
  edgeSampelLalu = edgeSekarang;

  if (!PID_AKTIF) {
    pidKoreksi = 0;
    return;
  }

  float error = SETPOINT_PULSA - kecepatanUkur;
  float turunan = (error - pidErrorLama) / dt;
  pidErrorLama = error;

  pidI += Ki * error * dt;
  pidI = constrain(pidI, -PID_KOREKSI_MAX, PID_KOREKSI_MAX);   // anti-windup

  float keluaran = Kp * error + pidI + Kd * turunan;
  pidKoreksi = constrain(keluaran, -PID_KOREKSI_MAX, PID_KOREKSI_MAX);
}

// PWM dasar + koreksi PID
int pwmBuka() {
  return constrain(SPEED_OPEN + (int)pidKoreksi, 0, 255);
}

int pwmTutup() {
  return constrain(SPEED_CLOSE + (int)pidKoreksi, 0, 255);
}

// ===== Ganti state =====
void ubahState(DoorState s) {
  Serial.print(">> ");
  Serial.print(namaState[state]);
  Serial.print(" -> ");
  Serial.println(namaState[s]);
  state = s;
  stateStart = millis();
  resetPID();
}

// ===== Fungsi motor =====
void motorForward(int speed) {
  motorDir = 1;
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, speed);
}

void motorReverse(int speed) {
  motorDir = -1;
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, speed);
}

void motorStop() {
  motorDir = 0;
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  analogWrite(PWMA, 0);
}

void setup() {
  Serial.begin(9600);

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  pinMode(IR_PIN, INPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, RISING);

  motorStop();
  encCount = 0;
  edgeCount = 0;

  Serial.println("=== Sistem pintu siap. Pintu harus dalam posisi TERTUTUP ===");
}

void loop() {
  bool orangLewat = (digitalRead(IR_PIN) == LOW);  // LOW = ada objek
  long pos = bacaPos();

  switch (state) {
    case CLOSED:
      motorStop();
      if (orangLewat) ubahState(OPENING);
      break;

    case OPENING:
      if (millis() - stateStart < OPEN_MS) {
        updatePID();
        motorForward(pwmBuka());
      } else {
        motorStop();
        holdStart = millis();
        ubahState(OPENED);
      }
      break;

    case OPENED:
      motorStop();
      if (orangLewat) holdStart = millis();
      if (millis() - holdStart >= HOLD_MS) ubahState(CLOSING);
      break;

    case CLOSING:
      if (orangLewat) {                        // ada halangan, buka lagi
        ubahState(OPENING);
        break;
      }
      if (millis() - stateStart < CLOSE_MS) {
        updatePID();
        motorReverse(pwmTutup());
      } else {
        motorStop();
        noInterrupts();
        encCount = 0;                          // anggap sudah tertutup
        interrupts();
        ubahState(CLOSED);
      }
      break;
  }

  // Debug: tampilkan tiap 500 ms
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print("Pos: ");
    Serial.print(pos);
    Serial.print("  Edge: ");
    Serial.print(bacaEdge());
    Serial.print("  Spd: ");
    Serial.print(kecepatanUkur);
    Serial.print("  Korek: ");
    Serial.print(pidKoreksi);
    Serial.print("  State: ");
    Serial.print(namaState[state]);
    Serial.print("  IR: ");
    Serial.println(orangLewat ? "ADA" : "kosong");
  }
}