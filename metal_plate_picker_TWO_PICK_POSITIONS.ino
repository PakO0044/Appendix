/*
 * METAL PLATE PICKER - TWO PICK POSITION SEQUENCE
 * Arduino Mega 2560 + TB6600 + Raspberry Pi Vision
 *
 * PINOUT:
 * X DIR = 30, Y DIR = 31, Z DIR = 32
 * X STEP/PULSE = 24, Y STEP/PULSE = 25, Z STEP/PULSE = 26
 * ENABLE = 13
 * LIMIT X = 10, LIMIT Y = 11, LIMIT Z = 12
 * START = 40, STOP = 41
 * VACUUM RELAY = 42
 * LCD I2C: SDA = 20, SCL = 21
 *
 * AXIS LIMITS:
 * X and Y axis maximum travel = 170 mm, belt-driven, 10 steps/mm
 * Z axis maximum travel = 200 mm, leadscrew-driven, 25 steps/mm
 *
 * RASPBERRY PI SERIAL COMMANDS:
 * A1P1, B1P1, C1P1, D1P1, E1P1 = one detected metal plate at Pick Position 1
 * A1P2, B1P2, C1P2, D1P2, E1P2 = one detected metal plate at Pick Position 2
 * A2, B2, C2, D2, E2                 = two detected metal plates
 * X                                  = no detected object
 * H                                  = home
 * T                                  = motor test
 * ?                                  = status
 *
 * SEQUENCE:
 * 1 object detected:
 *   - If command contains P1, pick from Pick Position 1.
 *   - If command contains P2, pick from Pick Position 2.
 *   - The Raspberry Pi must tell the Arduino where the one object is located.
 *
 * 2 objects detected:
 *   - Pick and place object at Position 1 first.
 *   - Pick and place object at Position 2 next.
 *
 * STOP button:
 *   - When the STOP button is held while a plate is being carried, the robot
 *     returns to the homing position while keeping the vacuum ON.
 *   - When START is pressed again, the robot places the held plate at the
 *     assigned placing position, turns vacuum OFF, then returns home.
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);   // Change 0x27 to 0x3F if LCD is blank

// ===================== PIN ASSIGNMENTS =====================
#define DIR_X        30
#define DIR_Y        31
#define DIR_Z        32

#define STEP_X       24
#define STEP_Y       25
#define STEP_Z       26

#define ENABLE_PIN   13

#define LIMIT_X      10
#define LIMIT_Y      11
#define LIMIT_Z      12
#define LIMIT_TRIGGERED_STATE LOW

#define BTN_START    40
#define BTN_STOP     41
#define START_PRESSED_STATE LOW
#define STOP_PRESSED_STATE  LOW

#define VACUUM_RELAY 42
#define RELAY_ON     HIGH
#define RELAY_OFF    LOW

// ===================== MOTION SETTINGS =====================
#define STEP_DELAY_US 700

#define X_STEPS_PER_MM 10
#define Y_STEPS_PER_MM 10
#define Z_STEPS_PER_MM 25

#define MAX_X_MM 170
#define MAX_Y_MM 170
#define MAX_Z_MM 200

#define DIR_POSITIVE HIGH
#define DIR_NEGATIVE LOW

// Y axis is reversed. Change these if your Y-axis moves opposite.
#define Y_DIR_POSITIVE LOW
#define Y_DIR_NEGATIVE HIGH

// STOP must be held this long to trigger homing stop
#define STOP_HOLD_TIME_MS 700

// After START, wait this long for Raspberry Pi camera detection
#define CAMERA_WAIT_TIMEOUT_MS 8000

// ===================== PICK AND PLACE COORDINATES =====================
// Edit these coordinates based on your actual machine calibration.
// X/Y maximum = 170 mm. Z maximum = 200 mm.

// Pick Position 1
#define PICK1_X 30
#define PICK1_Y 50

// Pick Position 2
#define PICK2_X 130
#define PICK2_Y 50

// Place Position 1
#define PLACE1_X 30
#define PLACE1_Y 130

// Place Position 2
#define PLACE2_X 130
#define PLACE2_Y 130

// Z positions
#define SAFE_Z  0
#define PICK_Z  160
#define PLACE_Z 160

// ===================== SYSTEM VARIABLES =====================
bool robotBusy = false;
bool stopRequested = false;
bool vacuumHolding = false;
bool systemArmed = false;
bool holdingPlateAtHome = false;
int heldPlatePosition = 1;
int activePickPosition = 1;

unsigned long armedStartTime = 0;
unsigned long stopHoldStartTime = 0;

long curX = 0;
long curY = 0;
long curZ = 0;

int requestedObjectCount = 1;
int singleObjectPosition = 1;     // 1 = Pick Position 1, 2 = Pick Position 2
char detectedPlateType = 'A';

// ===================== FUNCTION DECLARATIONS =====================
void lcdMsg(const char* l1, const char* l2 = "");
void showHomeStatus(const char* topLine);
void printStatus();

bool limitXTriggered();
bool limitYTriggered();
bool limitZTriggered();
bool isHomed();

bool startButtonPressed();
bool stopButtonPressed();

void enableMotors(bool en);
void vacuumOn();
void vacuumOff();

void pulseStep(int stepPin);
void checkStopButton();
bool axisLimitHit(int stepPin, bool dir);

long clampAxis(long value, long minVal, long maxVal);
long stepsForAxis(int stepPin, long distanceMm);

void stepAxis(int stepPin, int dirPin, long distanceMm, bool dir, const char* axisName);
void homeAxis(int stepPin, int dirPin, int limitPin, bool homeDir, const char* axisName);
void moveTo(long tx, long ty, long tz);

void goHome();
void stopAndReturnHome();
void placeHeldPlateFromHome();

void pickAndPlaceFromPosition(int positionNumber);
void executeCycle();

void motorTest();
void parsePiCommand(char firstChar);
void flushSerialLine();

// ===================== BASIC HELPERS =====================
bool limitXTriggered() { return digitalRead(LIMIT_X) == LIMIT_TRIGGERED_STATE; }
bool limitYTriggered() { return digitalRead(LIMIT_Y) == LIMIT_TRIGGERED_STATE; }
bool limitZTriggered() { return digitalRead(LIMIT_Z) == LIMIT_TRIGGERED_STATE; }

bool isHomed() {
  return limitXTriggered() && limitYTriggered() && limitZTriggered();
}

bool startButtonPressed() { return digitalRead(BTN_START) == START_PRESSED_STATE; }
bool stopButtonPressed()  { return digitalRead(BTN_STOP)  == STOP_PRESSED_STATE;  }

void lcdMsg(const char* l1, const char* l2) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(l1);
  lcd.setCursor(0, 1);
  lcd.print(l2);
}

void showHomeStatus(const char* topLine) {
  char line2[17];
  snprintf(line2, sizeof(line2), "X%d Y%d Z%d",
           limitXTriggered() ? 1 : 0,
           limitYTriggered() ? 1 : 0,
           limitZTriggered() ? 1 : 0);
  lcdMsg(topLine, line2);
}

void enableMotors(bool en) {
  // TB6600 commonly uses LOW = enabled. Change if your driver is opposite.
  digitalWrite(ENABLE_PIN, en ? LOW : HIGH);
}

void vacuumOn() {
  digitalWrite(VACUUM_RELAY, RELAY_ON);
  vacuumHolding = true;
  Serial.println("VACUUM_ON");
}

void vacuumOff() {
  digitalWrite(VACUUM_RELAY, RELAY_OFF);
  vacuumHolding = false;
  Serial.println("VACUUM_OFF");
}

void pulseStep(int stepPin) {
  digitalWrite(stepPin, HIGH);
  delayMicroseconds(STEP_DELAY_US);
  digitalWrite(stepPin, LOW);
  delayMicroseconds(STEP_DELAY_US);
}

// ===================== STOP BUTTON =====================
void checkStopButton() {
  if (stopButtonPressed()) {
    if (stopHoldStartTime == 0) {
      stopHoldStartTime = millis();
    }

    if (millis() - stopHoldStartTime >= STOP_HOLD_TIME_MS) {
      stopRequested = true;
      Serial.println("STOP_BUTTON_HELD");
    }
  } else {
    stopHoldStartTime = 0;
  }
}

// ===================== MOTION HELPERS =====================
bool axisLimitHit(int stepPin, bool dir) {
  if (stepPin == STEP_X && dir == DIR_NEGATIVE && limitXTriggered()) return true;
  if (stepPin == STEP_Y && dir == Y_DIR_NEGATIVE && limitYTriggered()) return true;
  if (stepPin == STEP_Z && dir == DIR_NEGATIVE && limitZTriggered()) return true;
  return false;
}

long clampAxis(long value, long minVal, long maxVal) {
  if (value < minVal) return minVal;
  if (value > maxVal) return maxVal;
  return value;
}

long stepsForAxis(int stepPin, long distanceMm) {
  if (stepPin == STEP_X) return distanceMm * X_STEPS_PER_MM;
  if (stepPin == STEP_Y) return distanceMm * Y_STEPS_PER_MM;
  if (stepPin == STEP_Z) return distanceMm * Z_STEPS_PER_MM;
  return distanceMm;
}

void stepAxis(int stepPin, int dirPin, long distanceMm, bool dir, const char* axisName) {
  digitalWrite(dirPin, dir);
  delayMicroseconds(10);

  long totalSteps = stepsForAxis(stepPin, abs(distanceMm));

  for (long i = 0; i < totalSteps; i++) {
    checkStopButton();
    if (stopRequested) return;

    if (axisLimitHit(stepPin, dir)) {
      Serial.print("LIMIT_HIT_");
      Serial.println(axisName);
      stopRequested = true;
      return;
    }

    pulseStep(stepPin);
  }
}

void homeAxis(int stepPin, int dirPin, int limitPin, bool homeDir, const char* axisName) {
  digitalWrite(dirPin, homeDir);
  delayMicroseconds(10);

  lcdMsg("HOMING AXIS", axisName);

  while (digitalRead(limitPin) != LIMIT_TRIGGERED_STATE) {
    pulseStep(stepPin);
  }

  Serial.print("LIMIT_REACHED_");
  Serial.println(axisName);
}

void moveTo(long tx, long ty, long tz) {
  tx = clampAxis(tx, 0, MAX_X_MM);
  ty = clampAxis(ty, 0, MAX_Y_MM);
  tz = clampAxis(tz, 0, MAX_Z_MM);

  long dx = tx - curX;
  long dy = ty - curY;
  long dz = tz - curZ;

  if (dx != 0) {
    stepAxis(STEP_X, DIR_X, abs(dx), dx > 0 ? DIR_POSITIVE : DIR_NEGATIVE, "X");
    if (stopRequested) return;
    curX = tx;
  }

  if (dy != 0) {
    stepAxis(STEP_Y, DIR_Y, abs(dy), dy > 0 ? Y_DIR_POSITIVE : Y_DIR_NEGATIVE, "Y");
    if (stopRequested) return;
    curY = ty;
  }

  if (dz != 0) {
    stepAxis(STEP_Z, DIR_Z, abs(dz), dz > 0 ? DIR_POSITIVE : DIR_NEGATIVE, "Z");
    if (stopRequested) return;
    curZ = tz;
  }
}

// ===================== HOMING AND STOP =====================
void goHome() {
  lcdMsg("HOMING...", "Please wait");
  Serial.println("HOMING_START");

  enableMotors(true);

  // Home Z first for safety, then X and Y.
  if (!limitZTriggered()) {
    homeAxis(STEP_Z, DIR_Z, LIMIT_Z, DIR_NEGATIVE, "Z");
  }

  if (!limitXTriggered()) {
    homeAxis(STEP_X, DIR_X, LIMIT_X, DIR_NEGATIVE, "X");
  }

  if (!limitYTriggered()) {
    homeAxis(STEP_Y, DIR_Y, LIMIT_Y, Y_DIR_NEGATIVE, "Y");
  }

  if (isHomed()) {
    curX = 0;
    curY = 0;
    curZ = 0;
    enableMotors(false);
    lcdMsg("HOME POSITION", "READY");
    Serial.println("READY");
  } else {
    enableMotors(false);
    showHomeStatus("HOME FAILED");
    Serial.println("HOME_FAILED");
    printStatus();
  }
}

void stopAndReturnHome() {
  lcdMsg("STOP HELD", "RETURN HOME");
  Serial.println("STOP_HELD_RETURN_HOME");

  enableMotors(true);

  /*
   * Updated STOP behavior:
   * If the robot is already holding a plate, the vacuum stays ON.
   * The robot returns to the homing position while holding the plate.
   * The plate will only be placed after the START button is pressed again.
   */
  if (vacuumHolding) {
    heldPlatePosition = activePickPosition;
    holdingPlateAtHome = true;

    lcdMsg("HOLDING PLATE", "RETURN HOME");
    Serial.println("STOP_HOLDING_PLATE_RETURN_HOME");
  } else {
    holdingPlateAtHome = false;
    lcdMsg("NO PLATE HELD", "RETURN HOME");
    Serial.println("STOP_NO_PLATE_RETURN_HOME");
  }

  // Raise Z before homing if possible.
  stopRequested = false;
  moveTo(curX, curY, SAFE_Z);

  stopRequested = false;
  goHome();

  robotBusy = false;
  stopRequested = false;
  systemArmed = false;
  stopHoldStartTime = 0;

  if (holdingPlateAtHome && vacuumHolding) {
    lcdMsg("PLATE AT HOME", "PRESS START");
    Serial.println("PLATE_HELD_AT_HOME_WAIT_START");
  } else {
    lcdMsg("STOP COMPLETE", "HOME READY");
    Serial.println("STOP_COMPLETE_HOME");
  }
}

void placeHeldPlateFromHome() {
  if (!holdingPlateAtHome || !vacuumHolding) {
    return;
  }

  if (!isHomed()) {
    showHomeStatus("PLACE BLOCKED");
    Serial.println("PLACE_HELD_BLOCKED_NOT_HOMED");
    return;
  }

  robotBusy = true;
  stopRequested = false;
  systemArmed = false;
  enableMotors(true);

  long placeX, placeY;

  if (heldPlatePosition == 1) {
    placeX = PLACE1_X;
    placeY = PLACE1_Y;
  } else {
    placeX = PLACE2_X;
    placeY = PLACE2_Y;
  }

  char line1[17];
  snprintf(line1, sizeof(line1), "PLACE HELD P%d", heldPlatePosition);

  lcdMsg(line1, "MOVE PLACE");
  Serial.print("PLACE_HELD_PLATE_POSITION_");
  Serial.println(heldPlatePosition);

  moveTo(placeX, placeY, SAFE_Z);
  if (stopRequested) {
    stopAndReturnHome();
    return;
  }

  lcdMsg(line1, "LOWERING Z");
  moveTo(placeX, placeY, PLACE_Z);
  if (stopRequested) {
    stopAndReturnHome();
    return;
  }

  lcdMsg(line1, "VACUUM OFF");
  vacuumOff();
  delay(700);

  holdingPlateAtHome = false;

  lcdMsg(line1, "RAISING Z");
  moveTo(placeX, placeY, SAFE_Z);
  if (stopRequested) {
    stopAndReturnHome();
    return;
  }

  lcdMsg("PLACE DONE", "RETURN HOME");
  goHome();

  enableMotors(false);
  robotBusy = false;
  stopRequested = false;
  systemArmed = false;

  lcdMsg("HOME READY", "PRESS START");
  Serial.println("HELD_PLATE_PLACED_DONE");
}

// ===================== PICK AND PLACE SEQUENCE =====================
void pickAndPlaceFromPosition(int positionNumber) {
  activePickPosition = positionNumber;
  long pickX, pickY, placeX, placeY;

  if (positionNumber == 1) {
    pickX = PICK1_X;
    pickY = PICK1_Y;
    placeX = PLACE1_X;
    placeY = PLACE1_Y;
  } else {
    pickX = PICK2_X;
    pickY = PICK2_Y;
    placeX = PLACE2_X;
    placeY = PLACE2_Y;
  }

  char line1[17];
  snprintf(line1, sizeof(line1), "PICK POS %d", positionNumber);
  lcdMsg(line1, "MOVE PICK");
  Serial.print("PICK_POSITION_");
  Serial.println(positionNumber);

  moveTo(pickX, pickY, SAFE_Z);
  if (stopRequested) return;

  lcdMsg(line1, "LOWERING Z");
  moveTo(pickX, pickY, PICK_Z);
  if (stopRequested) return;

  lcdMsg(line1, "VACUUM ON");
  heldPlatePosition = positionNumber;
  activePickPosition = positionNumber;
  vacuumOn();
  delay(1000);

  lcdMsg(line1, "RAISING Z");
  moveTo(pickX, pickY, SAFE_Z);
  if (stopRequested) return;

  snprintf(line1, sizeof(line1), "PLACE POS %d", positionNumber);
  lcdMsg(line1, "MOVE PLACE");
  moveTo(placeX, placeY, SAFE_Z);
  if (stopRequested) return;

  lcdMsg(line1, "LOWERING Z");
  moveTo(placeX, placeY, PLACE_Z);
  if (stopRequested) return;

  lcdMsg(line1, "VACUUM OFF");
  vacuumOff();
  delay(700);

  lcdMsg(line1, "RAISING Z");
  moveTo(placeX, placeY, SAFE_Z);
  if (stopRequested) return;

  Serial.print("POSITION_");
  Serial.print(positionNumber);
  Serial.println("_DONE");
}

void executeCycle() {
  if (stopButtonPressed()) {
    lcdMsg("STOP IS ACTIVE", "Release button");
    Serial.println("CYCLE_BLOCKED_STOP_ACTIVE");
    return;
  }

  if (!systemArmed) {
    lcdMsg("NOT ARMED", "PRESS START");
    Serial.println("CYCLE_BLOCKED_NOT_ARMED");
    return;
  }

  if (!isHomed()) {
    showHomeStatus("NOT HOMED");
    Serial.println("CYCLE_BLOCKED_NOT_HOMED");
    printStatus();
    return;
  }

  robotBusy = true;
  stopRequested = false;
  enableMotors(true);

  Serial.println("ACK");

  if (requestedObjectCount == 1) {
    char line2[17];
    snprintf(line2, sizeof(line2), "ONE OBJ P%d", singleObjectPosition);
    lcdMsg("CAM CONFIRMED", line2);
    delay(500);

    pickAndPlaceFromPosition(singleObjectPosition);

    if (stopRequested) {
      stopAndReturnHome();
      return;
    }
  } else {
    lcdMsg("CAM CONFIRMED", "TWO OBJECTS");
    delay(500);

    // Required sequence for 2 detected metal plates:
    // pick and place Position 1 first, then Position 2.
    pickAndPlaceFromPosition(1);
    if (stopRequested) {
      stopAndReturnHome();
      return;
    }

    delay(500);

    pickAndPlaceFromPosition(2);
    if (stopRequested) {
      stopAndReturnHome();
      return;
    }
  }

  lcdMsg("CYCLE DONE", "RETURN HOME");
  goHome();

  enableMotors(false);
  robotBusy = false;
  stopRequested = false;
  systemArmed = false;

  lcdMsg("CYCLE DONE", "PRESS START");
  Serial.println("DONE");
}

// ===================== SERIAL COMMAND PARSER =====================
void flushSerialLine() {
  while (Serial.available()) {
    char c = Serial.peek();
    if (c == '\n' || c == '\r') {
      Serial.read();
    } else {
      break;
    }
  }
}

void parsePiCommand(char firstChar) {
  detectedPlateType = firstChar;

  unsigned long startTime = millis();
  String suffix = "";

  while (millis() - startTime < 80) {
    while (Serial.available()) {
      char c = Serial.read();

      if (c == '\n' || c == '\r') {
        break;
      }

      suffix += c;
    }
  }

  suffix.trim();

  // Defaults
  requestedObjectCount = 1;
  singleObjectPosition = 1;

  // Supported:
  // A1P1 or A1P2 = one object at position 1 or position 2
  // A2 = two objects
  if (suffix.length() > 0) {
    if (suffix.charAt(0) == '2') {
      requestedObjectCount = 2;
      singleObjectPosition = 1;
    } else if (suffix.charAt(0) == '1') {
      requestedObjectCount = 1;

      int pIndex = suffix.indexOf('P');
      if (pIndex >= 0 && pIndex + 1 < suffix.length()) {
        char p = suffix.charAt(pIndex + 1);
        if (p == '2') {
          singleObjectPosition = 2;
        } else {
          singleObjectPosition = 1;
        }
      } else {
        // If Pi sends only A1 with no position, default to Position 1.
        singleObjectPosition = 1;
      }
    }
  }

  requestedObjectCount = constrain(requestedObjectCount, 1, 2);
  singleObjectPosition = constrain(singleObjectPosition, 1, 2);

  Serial.print("PLATE_TYPE=");
  Serial.print(detectedPlateType);
  Serial.print(" OBJECT_COUNT=");
  Serial.print(requestedObjectCount);
  Serial.print(" SINGLE_POSITION=");
  Serial.println(singleObjectPosition);
}

// ===================== TEST AND STATUS =====================
void motorTest() {
  lcdMsg("MOTOR TEST", "X Y Z");
  Serial.println("MOTOR_TEST_START");

  robotBusy = true;
  stopRequested = false;
  enableMotors(true);
  delay(300);

  stepAxis(STEP_X, DIR_X, 20, DIR_POSITIVE, "X");
  delay(300);
  stepAxis(STEP_X, DIR_X, 20, DIR_NEGATIVE, "X");
  delay(300);

  stepAxis(STEP_Y, DIR_Y, 20, Y_DIR_POSITIVE, "Y");
  delay(300);
  stepAxis(STEP_Y, DIR_Y, 20, Y_DIR_NEGATIVE, "Y");
  delay(300);

  stepAxis(STEP_Z, DIR_Z, 20, DIR_POSITIVE, "Z");
  delay(300);
  stepAxis(STEP_Z, DIR_Z, 20, DIR_NEGATIVE, "Z");
  delay(300);

  enableMotors(false);
  robotBusy = false;
  stopRequested = false;

  lcdMsg("MOTOR TEST", "DONE");
  Serial.println("MOTOR_TEST_DONE");
}

void printStatus() {
  Serial.print("RAW_LIMIT_X=");
  Serial.print(digitalRead(LIMIT_X));
  Serial.print(" RAW_LIMIT_Y=");
  Serial.print(digitalRead(LIMIT_Y));
  Serial.print(" RAW_LIMIT_Z=");
  Serial.print(digitalRead(LIMIT_Z));

  Serial.print(" TRIG_X=");
  Serial.print(limitXTriggered() ? 1 : 0);
  Serial.print(" TRIG_Y=");
  Serial.print(limitYTriggered() ? 1 : 0);
  Serial.print(" TRIG_Z=");
  Serial.print(limitZTriggered() ? 1 : 0);

  Serial.print(" HOMED=");
  Serial.print(isHomed() ? "YES" : "NO");

  Serial.print(" START=");
  Serial.print(startButtonPressed() ? 1 : 0);

  Serial.print(" STOP=");
  Serial.print(stopButtonPressed() ? 1 : 0);

  Serial.print(" VAC=");
  Serial.print(vacuumHolding ? "ON" : "OFF");

  Serial.print(" ARMED=");
  Serial.print(systemArmed ? "YES" : "NO");

  Serial.print(" HOLDING_AT_HOME=");
  Serial.print(holdingPlateAtHome ? "YES" : "NO");

  Serial.print(" HELD_POS=");
  Serial.print(heldPlatePosition);

  Serial.print(" COUNT=");
  Serial.print(requestedObjectCount);

  Serial.print(" SINGLE_POS=");
  Serial.println(singleObjectPosition);
}

// ===================== SETUP AND LOOP =====================
void setup() {
  pinMode(DIR_X, OUTPUT);
  pinMode(DIR_Y, OUTPUT);
  pinMode(DIR_Z, OUTPUT);

  pinMode(STEP_X, OUTPUT);
  pinMode(STEP_Y, OUTPUT);
  pinMode(STEP_Z, OUTPUT);

  pinMode(ENABLE_PIN, OUTPUT);

  pinMode(LIMIT_X, INPUT_PULLUP);
  pinMode(LIMIT_Y, INPUT_PULLUP);
  pinMode(LIMIT_Z, INPUT_PULLUP);

  pinMode(BTN_START, INPUT_PULLUP);
  pinMode(BTN_STOP, INPUT_PULLUP);

  pinMode(VACUUM_RELAY, OUTPUT);

  enableMotors(false);
  vacuumOff();

  Serial.begin(115200);

  Wire.begin();
  lcd.init();
  lcd.backlight();

  lcdMsg("SYSTEM BOOT", "I2C LCD");
  delay(1000);

  if (isHomed()) {
    lcdMsg("HOME DETECTED", "PRESS START");
  } else {
    showHomeStatus("NOT HOMED");
  }

  Serial.println("READY");
  printStatus();
}

void loop() {
  static unsigned long lastDisplay = 0;

  // Idle display update
  if (!robotBusy && millis() - lastDisplay > 1000) {
    lastDisplay = millis();

    if (isHomed()) {
      if (holdingPlateAtHome && vacuumHolding) {
        lcdMsg("PLATE AT HOME", "PRESS START");
      } else if (systemArmed) {
        lcdMsg("SYSTEM ARMED", "WAIT CAMERA");
      } else {
        lcdMsg("HOME DETECTED", "PRESS START");
      }
    } else {
      showHomeStatus("NOT HOMED");
    }
  }

  // If START was pressed but Pi does not confirm any object, cancel armed state.
  if (systemArmed && !robotBusy && (millis() - armedStartTime >= CAMERA_WAIT_TIMEOUT_MS)) {
    systemArmed = false;
    lcdMsg("NO OBJECT", "HOME READY");
    Serial.println("CAMERA_TIMEOUT_NO_OBJECT");

    if (!isHomed()) {
      goHome();
    }
  }

  // STOP button behavior during operation
  if (robotBusy) {
    checkStopButton();

    if (stopRequested) {
      stopAndReturnHome();
      return;
    }
  }

  // START behavior:
  // 1. If a plate is being held at home after STOP, START places that held plate.
  // 2. If no plate is held, START arms the robot and waits for Raspberry Pi detection.
  if (startButtonPressed() && !robotBusy) {
    delay(50);

    if (startButtonPressed()) {
      if (isHomed()) {
        if (holdingPlateAtHome && vacuumHolding) {
          Serial.println("START_PRESSED_PLACE_HELD_PLATE");
          placeHeldPlateFromHome();
        } else {
          systemArmed = true;
          armedStartTime = millis();
          lcdMsg("SYSTEM ARMED", "WAIT CAMERA");
          Serial.println("SYSTEM_ARMED_WAITING_CAMERA");
        }
      } else {
        systemArmed = false;
        showHomeStatus("START BLOCKED");
        Serial.println("START_BLOCKED_NOT_HOMED");
        printStatus();
      }

      while (startButtonPressed()) {
        delay(10);
      }
    }
  }

  // Serial commands from Raspberry Pi or Serial Monitor
  if (Serial.available() > 0 && !robotBusy) {
    char cmd = Serial.read();

    if (cmd == '\n' || cmd == '\r') return;

    if (cmd == '?') {
      printStatus();
      return;
    }

    if (cmd == 'T') {
      motorTest();
      return;
    }

    if (cmd == 'H') {
      goHome();
      return;
    }

    if (cmd >= 'A' && cmd <= 'E') {
      parsePiCommand(cmd);

      if (!systemArmed) {
        lcdMsg("CAM DETECTED", "PRESS START");
        Serial.println("PI_DETECTED_BUT_NOT_ARMED");
        return;
      }

      if (isHomed()) {
        executeCycle();
      } else {
        systemArmed = false;
        showHomeStatus("PI BLOCKED");
        Serial.println("PI_BLOCKED_NOT_HOMED");
        printStatus();
      }

      return;
    }

    if (cmd == 'X') {
      if (systemArmed) {
        lcdMsg("SYSTEM ARMED", "NO PLATE YET");
        Serial.println("ARMED_NO_PLATE_YET");
      } else {
        if (isHomed()) {
          lcdMsg("HOME READY", "PRESS START");
        } else {
          showHomeStatus("NOT HOMED");
        }
        Serial.println("READY");
      }
      return;
    }

    Serial.print("UNKNOWN_CMD:");
    Serial.println(cmd);
  }
}
