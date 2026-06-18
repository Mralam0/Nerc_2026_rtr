// ========================================================
// SPEEDS
// ========================================================

#define BASE_SPEED 240

#define TURN_FAST 105
#define TURN_SLOW 23

#define KP 17.2
#define KD 16.5

#define MAX_CORRECTION 40

#define BEEP_MS 80

// ========================================================
// TURN RECOVERY LIMITER
// ========================================================
int approachJ1 = 100;
int recoverySpeed = 105;

// ========================================================
// MOTOR PINS
// ========================================================

#define PWMA 6
#define AIN1 8
#define AIN2 7

#define PWMB 5
#define BIN1 10
#define BIN2 9

#define STBY 4

// ========================================================
// SENSOR PINS
// ========================================================

#define LW A4
#define LE A3
#define C A2
#define RE A1
#define RW A0

// ========================================================
// OTHER PINS
// ========================================================

#define BTN 2
#define BUZZER 3
#define WALL_IR 11

// ========================================================
// STATES
// ========================================================

enum State {
  FOLLOW,
  TURN,
  BIAS_RIGHT,
  STOPPED
};

State state = FOLLOW;

// ========================================================
// GLOBALS
// ========================================================

volatile bool running = false;

volatile bool btnPressed = false;

bool sLW, sLE, sC, sRE, sRW;

int lastError = 0;

int junctionCount = 0;

bool junctionArmed = true;

bool turnStarted = false;

bool turnWideAuth = false;

bool turnEdgeAuth = false;

bool turnRight = true;

bool ramp22Lock = false;

bool rampExitMode = false;

int currentBaseSpeed = approachJ1;

bool recoveryLimiterActive = false;

bool wallStopArmed = false;

// ========================================================
// J18 DIAGONAL MODE
// ========================================================

bool j18DiagonalMode = false;

// ========================================================
// APPROACH SPEEDS
// ========================================================

int approachJ4 = 105;
int approachJ7 = 110;

int approachJ11 = 85;
int approachJ16 = 110;
int approachJ18 = 80;
int approachJ23 = 255;
// J21 -> J22
int approachJ22 = 110;
int approachJ21 = 110;
// speed after J21 turn before J22
int speedBetween21And22 = 100;

// speed after J23 before J24
int approachJ24 = 60;

// ========================================================
// PREPARE TURN FLAGS
// ========================================================

bool prepareRightTurn = false;

bool prepareLeftTurn = false;

// ========================================================
// SENSORS
// ========================================================

void readSensors() {

  sLW = digitalRead(LW);

  sLE = digitalRead(LE);

  sC = digitalRead(C);

  sRE = digitalRead(RE);

  sRW = digitalRead(RW);
}

// ========================================================
// BUZZER
// ========================================================

void beep(int ms) {

  digitalWrite(BUZZER, HIGH);

  delay(ms);

  digitalWrite(BUZZER, LOW);
}

// ========================================================
// MOTORS
// ========================================================

void driveA(int s) {

  if (s > 0) {

    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);

    analogWrite(PWMA, s);
  }

  else if (s < 0) {

    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);

    analogWrite(PWMA, -s);
  }

  else {

    analogWrite(PWMA, 0);
  }
}

void driveB(int s) {

  if (s > 0) {

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);

    analogWrite(PWMB, s);
  }

  else if (s < 0) {

    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);

    analogWrite(PWMB, -s);
  }

  else {

    analogWrite(PWMB, 0);
  }
}

void setMotors(int L, int R) {

  driveA(L);

  driveB(R);
}

void stopMotors() {

  driveA(0);

  driveB(0);
}

// ========================================================
// PID
// ========================================================

int computeError() {

  if (!sLE && sC && !sRE) return 0;

  if (sLE && sC && !sRE) return 1;

  if (!sLE && sC && sRE) return -1;

  if (sLE && !sC && !sRE) return 2;

  if (!sLE && !sC && sRE) return -2;

  return lastError;
}

// ========================================================
// FOLLOW LINE
// ========================================================

void followLine() {

  int error = computeError();

  // ======================================================
  // J18 DIAGONAL LOCK
  // ======================================================

  if (j18DiagonalMode) {

    if (
      sLW &&
      !sC &&
      !sRE
    ) {

      error = 1;
    }

    if (
      sLE &&
      sC &&
      !sRE
    ) {

      error = 2;
    }

    if (
      !sLW &&
      sLE &&
      sC
    ) {

      j18DiagonalMode = false;
    }
  }

  int correction =
    constrain(
      KP * error + KD * (error - lastError),
      -MAX_CORRECTION,
      MAX_CORRECTION);

  lastError = error;

  int limitedBaseSpeed = currentBaseSpeed;

  if (recoveryLimiterActive) {

    limitedBaseSpeed = min(limitedBaseSpeed, recoverySpeed);
  }

  setMotors(
    constrain(limitedBaseSpeed + correction, 0, 255),
    constrain(limitedBaseSpeed - correction, 0, 255));
}

// ========================================================
// RIGHT BIAS FOLLOW
// ========================================================

void followBiasRight() {

  int error = computeError();

  int correction =
    constrain(
      KP * error + KD * (error - lastError),
      -MAX_CORRECTION,
      MAX_CORRECTION);

  lastError = error;

  setMotors(
    constrain(currentBaseSpeed + correction, 0, 255),
    constrain(currentBaseSpeed - correction + 85, 0, 255));
}

// ========================================================
// START TURN
// ========================================================

void startTurnRight() {

  turnRight = true;

  turnStarted = false;

  turnWideAuth = false;

  turnEdgeAuth = false;

  recoveryLimiterActive = true;

  state = TURN;
}

void startTurnLeft() {

  turnRight = false;

  turnStarted = false;

  turnWideAuth = false;

  turnEdgeAuth = false;

  recoveryLimiterActive = true;

  state = TURN;
}

// ========================================================
// PREPARE APPROACH
// ========================================================

void prepareApproach(int speed, bool rightTurn) {

  currentBaseSpeed = speed;

  prepareRightTurn = rightTurn;

  prepareLeftTurn = !rightTurn;
}

// ========================================================
// TURN
// ========================================================

void updateTurn() {

  readSensors();

  if (turnRight) {

    setMotors(TURN_SLOW, TURN_FAST);
  }

  else {

    setMotors(TURN_FAST, TURN_SLOW);
  }

// ======================================================
// SPECIAL J18
// ======================================================

if (junctionCount == 18) {

  if (sRE) {

    lastError = 0;

    currentBaseSpeed = BASE_SPEED;

    state = FOLLOW;
  }

  return;
}

// ======================================================
// SPECIAL J21
// ======================================================

if (junctionCount == 21) {

  if (sC) {

    lastError = 0;

    currentBaseSpeed = BASE_SPEED;

    j18DiagonalMode = false;

    state = FOLLOW;
  }

  return;
}

  // ======================================================
  // STEP 1
  // LEAVE OLD JUNCTION
  // ======================================================

  if (!turnStarted) {

    if (
      !sLW && !sLE && !sC && !sRE && !sRW) {

      turnStarted = true;
    }

    return;
  }

  // ======================================================
  // STEP 2
  // WIDE AUTH
  // ======================================================

  if (!turnWideAuth) {

    if (turnRight && sRW) {

      turnWideAuth = true;
    }

    if (!turnRight && sLW) {

      turnWideAuth = true;
    }

    return;
  }

  // ======================================================
  // STEP 3
  // EDGE AUTH
  // ======================================================

  if (!turnEdgeAuth) {

    if (turnRight && sRE) {

      turnEdgeAuth = true;
    }

    if (!turnRight && sLE) {

      turnEdgeAuth = true;
    }

    return;
  }

  // ======================================================
  // STEP 4
  // CENTER CAPTURE
  // ======================================================

  if (sC) {

    lastError = 0;

    if (junctionCount == 24) {

      wallStopArmed = true;

    } else {

      currentBaseSpeed = BASE_SPEED;
    }

    state = FOLLOW;

    return;
  }
}

// ========================================================
// JUNCTIONS
// ========================================================

bool fullJunction() {

  return (
    sLW && sLE && sC && sRE && sRW);
}

bool halfLeftJunction() {

  return (
    sLW && sLE && sC);
}

bool halfRightJunction() {

  return (
    !sLW && sC && sRE && sRW);
}

void checkJunction() {

  if (ramp22Lock) return;

  if (!sLW && !sRW) {

    junctionArmed = true;
  }

  if (
    sLW && !sRE) {

    junctionArmed = true;
  }

  if (
    !sRW && !sRE) {

    junctionArmed = true;
  }

  if (!junctionArmed) return;

  bool junctionDetected = false;

  if (fullJunction()) {

    junctionDetected = true;
  }

  if (
    junctionCount == 17 &&
    halfLeftJunction()) {

    junctionDetected = true;
  }

  if (
    junctionCount == 18 &&
    halfLeftJunction()) {

    junctionDetected = true;
  }

  if (
    junctionCount == 19 &&
    halfLeftJunction()) {

    junctionDetected = true;
  }

if (
    junctionCount == 21 &&
    halfRightJunction()) {

    junctionDetected = true;
}

if (
    junctionCount == 22 &&
    halfRightJunction()) {

    junctionDetected = true;
}

  if (!junctionDetected) return;

  junctionArmed = false;

  junctionCount++;

  if (junctionCount > 25) junctionCount = 25;

  if (recoveryLimiterActive) {

    recoveryLimiterActive = false;
  }

  beep(BEEP_MS);
  if (junctionCount == 1) {

    currentBaseSpeed = BASE_SPEED;
}

  if (junctionCount == 3) {

    prepareApproach(approachJ4, true);
  }

  if (junctionCount == 6) {

    prepareApproach(approachJ7, true);
  }
if (junctionCount == 20) {

    prepareApproach(approachJ21, true);
  }
  if (junctionCount == 22) {

    prepareApproach(approachJ23, true);
  }
  if (junctionCount == 10) {

    prepareApproach(approachJ11, false);
  }

  if (junctionCount == 15) {

    prepareApproach(approachJ16, false);
  }

  if (junctionCount == 17) {

    prepareApproach(approachJ18, false);
  }

  if (junctionCount == 21) {

    prepareApproach(approachJ22, true);
  }

  if (junctionCount == 23) {

    prepareApproach(approachJ24, true);
  delay(150);
    state = BIAS_RIGHT;
    
  }

  if (junctionCount == 4 && prepareRightTurn) {

    prepareRightTurn = false;

    startTurnRight();
  }

  if (junctionCount == 7 && prepareRightTurn) {

    prepareRightTurn = false;

    startTurnRight();
  }

  if (junctionCount == 11 && prepareLeftTurn) {

    prepareLeftTurn = false;

    startTurnLeft();
  }

  if (junctionCount == 16 && prepareLeftTurn) {

    prepareLeftTurn = false;

    startTurnLeft();
  }

  if (junctionCount == 18 && prepareLeftTurn) {

    prepareLeftTurn = false;

    startTurnLeft();
  }
  if (junctionCount == 22 && prepareRightTurn) {

    prepareRightTurn = false;

    startTurnRight();
  }

  if (junctionCount == 24 && prepareRightTurn) {

    prepareRightTurn = false;

    startTurnRight();
  }

}

// ========================================================
// BUTTON ISR
// ========================================================

void btnISR() {

  if (!running) {

    btnPressed = true;
  }
}
// ========================================================
// SETUP
// ========================================================

void setup() {

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);

  digitalWrite(STBY, HIGH);

  pinMode(LW, INPUT);
  pinMode(LE, INPUT);
  pinMode(C, INPUT);
  pinMode(RE, INPUT);
  pinMode(RW, INPUT);

  pinMode(BTN, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(BTN), btnISR, FALLING);

  pinMode(BUZZER, OUTPUT);

  pinMode(WALL_IR, INPUT);

  digitalWrite(BUZZER, LOW);

  stopMotors();
}

// ========================================================
// LOOP
// ========================================================

void loop() {
if (btnPressed && !running) {

    btnPressed = false;

    running = true;

    state = FOLLOW;

    junctionCount = 0;

    junctionArmed = true;

    turnStarted = false;

    turnWideAuth = false;

    turnEdgeAuth = false;

    ramp22Lock = false;

    rampExitMode = false;

    currentBaseSpeed = approachJ1;

    prepareRightTurn = false;

    prepareLeftTurn = false;

    recoveryLimiterActive = false;

    j18DiagonalMode = false;

    wallStopArmed = false;

    lastError = 0;
}

  if (!running) return;

  switch (state) {

    case FOLLOW:

      readSensors();

      checkJunction();

      if (state != FOLLOW) break;

      if (wallStopArmed && !digitalRead(WALL_IR)) {

        stopMotors();

        state = STOPPED;

        break;
      }

      followLine();

      break;

    case TURN:

      updateTurn();

      break;

   case BIAS_RIGHT:

  readSensors();

  checkJunction();

  if (state != BIAS_RIGHT) break;

  if (!sLE && sC && !sRE) {

    state = FOLLOW;

    lastError = 0;

    break;
  }

  followBiasRight();

  break;

    case STOPPED:

      stopMotors();

      break;
  }
}