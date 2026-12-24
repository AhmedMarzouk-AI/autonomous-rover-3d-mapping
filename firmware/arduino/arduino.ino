#include <Arduino.h>
#include <SoftwareSerial.h>

// Configuration
#define PIN_ESP_RX          10
#define PIN_ESP_TX          11
#define UART_BAUD           9600UL

#define PIN_IR_LEFT         2
#define PIN_IR_RIGHT        3
#define PIN_TRIG_FRONT      4
#define PIN_ECHO_FRONT      5
#define PIN_TRIG_REAR       6
#define PIN_ECHO_REAR       7
#define PIN_SERVO_PAN       9

#define IR_HAZARD_STATE     HIGH
#define SERVO_INVERT_DIR    false
#define FRONT_OFFSET_CM     0
#define REAR_OFFSET_CM      0
#define MIN_VALID_CM        4
#define MAX_VALID_CM        160
#define CLEAR_CM            300

#define PAN_SECTORS         13
#define SWEEP_MS            140UL

// State
static SoftwareSerial espSerial(PIN_ESP_RX, PIN_ESP_TX);
static int           sectorIdx    = 6;
static int           sweepDir     = 1;
static int           curTheta     = 90;
static int           lastIrL      = -1;
static int           lastIrR      = -1;
static unsigned long lastStepMs   = 0;

// Servo PWM
static void setupServoHardwarePWM() {
  pinMode(PIN_SERVO_PAN, OUTPUT);
  TCCR1A = (1 << COM1A1) | (1 << WGM11);
  TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
  ICR1   = 39999;
  TIMSK1 = 0;
}

static void setServoAngle(int logicalAngle) {
  logicalAngle = constrain(logicalAngle, 0, 180);
  curTheta = logicalAngle;
  int physAngle = SERVO_INVERT_DIR ? (180 - logicalAngle) : logicalAngle;
  OCR1A = (uint16_t)map(physAngle, 0, 180, 1250, 4750);
}

// IR and sonar
static void checkIRImmediate() {
  int l = (digitalRead(PIN_IR_LEFT)  == IR_HAZARD_STATE) ? 1 : 0;
  int r = (digitalRead(PIN_IR_RIGHT) == IR_HAZARD_STATE) ? 1 : 0;
  if (l != lastIrL || r != lastIrR) {
    lastIrL = l;
    lastIrR = r;
    espSerial.print(F("I:"));
    espSerial.print(l);
    espSerial.print(',');
    espSerial.println(r);
  }
}

static void waitWithIR(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) checkIRImmediate();
}

static int readSinglePing(uint8_t trigPin, uint8_t echoPin, int offsetCm) {
  digitalWrite(trigPin, LOW);  delayMicroseconds(3);
  digitalWrite(trigPin, HIGH); delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long dur = pulseIn(echoPin, HIGH, 12000UL);
  if (dur == 0) return CLEAR_CM;

  int cm = (int)((dur * 0.0343f * 0.5f) + 0.5f) + offsetCm;
  if (cm < MIN_VALID_CM || cm > MAX_VALID_CM) return CLEAR_CM;
  return cm;
}

static int readDistanceCm(uint8_t trigPin, uint8_t echoPin, int offsetCm) {
  int a = readSinglePing(trigPin, echoPin, offsetCm);
  delay(8);
  int b = readSinglePing(trigPin, echoPin, offsetCm);
  if (a == CLEAR_CM && b == CLEAR_CM) return CLEAR_CM;

  delay(8);
  int c = readSinglePing(trigPin, echoPin, offsetCm);
  if ((a == CLEAR_CM) + (b == CLEAR_CM) + (c == CLEAR_CM) >= 2) return CLEAR_CM;

  int med;
  if      ((a <= b && b <= c) || (c <= b && b <= a)) med = b;
  else if ((b <= a && a <= c) || (c <= a && a <= b)) med = a;
  else                                               med = c;

  if (abs(a - b) > 15 && abs(b - c) > 15 && abs(a - c) > 15) return CLEAR_CM;
  return med;
}

static void measureAndSend() {
  int rFront = readDistanceCm(PIN_TRIG_FRONT, PIN_ECHO_FRONT, FRONT_OFFSET_CM);
  checkIRImmediate();
  waitWithIR(20);

  int rRear = readDistanceCm(PIN_TRIG_REAR, PIN_ECHO_REAR, REAR_OFFSET_CM);
  int l = (digitalRead(PIN_IR_LEFT)  == IR_HAZARD_STATE) ? 1 : 0;
  int r = (digitalRead(PIN_IR_RIGHT) == IR_HAZARD_STATE) ? 1 : 0;
  lastIrL = l;
  lastIrR = r;

  espSerial.print(F("D:"));
  espSerial.print(curTheta); espSerial.print(',');
  espSerial.print(rFront);   espSerial.print(',');
  espSerial.print(rRear);    espSerial.print(',');
  espSerial.print(l);        espSerial.print(',');
  espSerial.println(r);
}

static void performFullScan() {
  digitalWrite(LED_BUILTIN, HIGH);
  setServoAngle(0);
  waitWithIR(300);

  for (int idx = 0; idx < PAN_SECTORS; idx++) {
    setServoAngle(idx * 15);
    waitWithIR(110);
    measureAndSend();
  }

  sectorIdx = 6;
  sweepDir  = 1;
  setServoAngle(90);
  waitWithIR(260);

  while (espSerial.available()) espSerial.read();
  espSerial.println(F("DONE"));
  digitalWrite(LED_BUILTIN, LOW);
}

// Setup and loop
void setup() {
  espSerial.begin(UART_BAUD);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_IR_LEFT, INPUT);
  pinMode(PIN_IR_RIGHT, INPUT);
  pinMode(PIN_TRIG_FRONT, OUTPUT); digitalWrite(PIN_TRIG_FRONT, LOW);
  pinMode(PIN_ECHO_FRONT, INPUT);
  pinMode(PIN_TRIG_REAR, OUTPUT);  digitalWrite(PIN_TRIG_REAR, LOW);
  pinMode(PIN_ECHO_REAR, INPUT);

  setupServoHardwarePWM();
  setServoAngle(90);
  delay(400);
  lastStepMs = millis();
}

void loop() {
  checkIRImmediate();

  while (espSerial.available()) {
    char cmd = (char)espSerial.read();
    if (cmd == 'S') {
      performFullScan();
      lastStepMs = millis();
    } else if (cmd == 'H') {
      sectorIdx = 6;
      sweepDir  = 1;
      setServoAngle(90);
      lastStepMs = millis();
    }
  }

  unsigned long now = millis();
  if (now - lastStepMs >= SWEEP_MS) {
    lastStepMs = now;
    measureAndSend();

    sectorIdx += sweepDir;
    if (sectorIdx >= PAN_SECTORS - 1) {
      sectorIdx = PAN_SECTORS - 1;
      sweepDir  = -1;
    } else if (sectorIdx <= 0) {
      sectorIdx = 0;
      sweepDir  = 1;
    }
    setServoAngle(sectorIdx * 15);
  }
}
