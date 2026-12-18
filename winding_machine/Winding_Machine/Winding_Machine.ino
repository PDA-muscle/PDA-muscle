#include <GyverStepper.h>


const int COIL_WIDTH = 1400;// 10^-2 mm
const int WIRE_DIAM = 14;//10^-2 mm
const int ISOLATE_LAYER = 3;//10^-2 mm
const int LAYERS = 4;//coil layers


const int SCREW_PITCH   = 80;   // 10^-2mm
const int BACKLASH      = 0;   // 10^-2mm

int UNIFORM_TURNS[LAYERS];

const int ADC_COUNT = 15;//ADC-coil

const int ROTATE_PIN_DIR  = 7;
const int ROTATE_PIN_STEP = 8;
const int ROTATE_PIN_EN   = 9;

const int MOVE_PIN_DIR  = 2;
const int MOVE_PIN_STEP = 3;
const int MOVE_PIN_EN   = 4;

GStepper<STEPPER2WIRE> rotator(3200, ROTATE_PIN_STEP, ROTATE_PIN_DIR, ROTATE_PIN_EN);
GStepper<STEPPER2WIRE> mover(3200, MOVE_PIN_STEP, MOVE_PIN_DIR, MOVE_PIN_EN);


const int PIN_LIM_DOWN  = 6;
const int PIN_BTN_PROG_1  = 11;
const int PIN_BTN_PROG_2 = A2;
const int PIN_BTN_PROG_3  = A4;


const int PIN_LED_PROG_1  = A5;
const int PIN_LED_PROG_2 = A1;
const int PIN_LED_PROG_3  = A3;
const int PIN_LED_ALARM = 13;


const long STEPS_PER_REV = 3200;
const int  DIR_SIGN = 1;
const int ROTATE_SIGN = 1;
const int  MAX_SPEED = 2600;
const int  ACCEL = 1800;
const int HOME_SPEED = 1500;



bool isHomed = false;

bool isPressed(int pin) {
    if (digitalRead(pin) == LOW) {
      delay(40);
      if (digitalRead(pin) == LOW) {
        while (digitalRead(pin) == LOW) {
        }
        return true;
      }
    }
  return false;
}

void setup() {

  int fullLayerTurns = COIL_WIDTH / (WIRE_DIAM + ISOLATE_LAYER);
  if (fullLayerTurns < 1) fullLayerTurns = 1;

  for (int i = 0; i < LAYERS; i++) {
    UNIFORM_TURNS[i] = fullLayerTurns;
  }

  pinMode(PIN_BTN_PROG_1, INPUT_PULLUP);
  pinMode(PIN_BTN_PROG_2, INPUT_PULLUP);
  pinMode(PIN_BTN_PROG_3, INPUT_PULLUP);
  pinMode(PIN_LIM_DOWN, INPUT_PULLUP);

  pinMode(PIN_LED_PROG_1, OUTPUT);
  pinMode(PIN_LED_PROG_2, OUTPUT);
  pinMode(PIN_LED_PROG_3, OUTPUT);
  pinMode(PIN_LED_ALARM, OUTPUT);

  digitalWrite(PIN_LED_PROG_1, HIGH);  delay(150); digitalWrite(PIN_LED_PROG_1, LOW);
  digitalWrite(PIN_LED_PROG_2, HIGH); delay(150); digitalWrite(PIN_LED_PROG_2, LOW);
  digitalWrite(PIN_LED_PROG_3, HIGH);  delay(150); digitalWrite(PIN_LED_PROG_3, LOW);

  Serial.begin(115200);
  Serial.println("start");

  mover.setRunMode(FOLLOW_POS);
  mover.setMaxSpeed(MAX_SPEED);
  mover.setAcceleration(ACCEL);
  mover.autoPower(false);
  mover.disable();

  rotator.setRunMode(FOLLOW_POS);
  rotator.setMaxSpeed(MAX_SPEED);
  rotator.setAcceleration(ACCEL);
  rotator.autoPower(false);
  rotator.disable();

  if (digitalRead(PIN_LIM_DOWN) == LOW) {
    mover.enable();
    homeToBottom();
    mover.disable();
    isHomed = true;
  } else {
    isHomed = false;
  }
}
void blinkDenied() {
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED_ALARM, HIGH);
    delay(80);
    digitalWrite(PIN_LED_ALARM, LOW);
    delay(80);
  }
}

void homeToBottom() {
  mover.setRunMode(KEEP_SPEED);
  mover.setSpeed(-DIR_SIGN * HOME_SPEED);

  while (digitalRead(PIN_LIM_DOWN) == LOW) {
    mover.tick();
  }
  mover.brake();
  delay(150);

  while (digitalRead(PIN_LIM_DOWN) == HIGH) {

    mover.setRunMode(FOLLOW_POS);
    mover.reset();
    mover.setTarget(DIR_SIGN * HOME_SPEED);
    while (mover.tick()) {}
  }
  delay(200);
}

void waitForContinue(int btnPin, int ledPin) {
  unsigned long prevMillis = 0;
  bool ledState = false;

  while (true) {
    if (millis() - prevMillis >= 300) {
      prevMillis = millis();
      ledState = !ledState;
      digitalWrite(ledPin, ledState);
    }
    if (isPressed(btnPin)) {
      delay(300);
      return;
    }
  }
}

void allLedsOff() {
  digitalWrite(PIN_LED_PROG_1, LOW);
  digitalWrite(PIN_LED_PROG_2, LOW);
  digitalWrite(PIN_LED_PROG_3, LOW);
  digitalWrite(PIN_LED_ALARM, LOW);
}
void finishCycle(int activeLedPin) {
  digitalWrite(activeLedPin, LOW);
  delay(5000);
  mover.disable();
  rotator.disable();
}

void abortEmergency() {
  isHomed = false;
  allLedsOff();
  mover.disable();
  rotator.disable();
  for (int i = 0; i < 6; i++) {
    digitalWrite(PIN_LED_ALARM, HIGH);
    delay(120);
    digitalWrite(PIN_LED_ALARM, LOW);
    delay(120);
  }
}
bool moveCarriageOnly(long deltaSteps, bool movingDown) {
  mover.setRunMode(FOLLOW_POS);
  mover.setMaxSpeed(MAX_SPEED);
  mover.setAcceleration(ACCEL);
  mover.setTarget(deltaSteps, RELATIVE);
  while (mover.tick()) {
    if (movingDown && digitalRead(PIN_LIM_DOWN) == HIGH) {
      mover.brake();
      return false;
    }
  }
  return true;
}

bool moveRelative(int turns, long dir, bool movingDown) {
  long rotSteps  = (long)ROTATE_SIGN * turns * STEPS_PER_REV;
  long wireStep  = WIRE_DIAM + ISOLATE_LAYER;
  long moveSteps = dir * ((long)turns * wireStep * STEPS_PER_REV) / SCREW_PITCH;

  float ratio = (float)abs(moveSteps) / (float)abs(rotSteps);
  mover.setRunMode(FOLLOW_POS);
  mover.setMaxSpeed(max(2, (int)(MAX_SPEED * ratio)));
  mover.setAcceleration(max(2, (int)(ACCEL * ratio)));
  mover.setTarget(moveSteps, RELATIVE);

  rotator.setRunMode(FOLLOW_POS);
  rotator.setMaxSpeed(MAX_SPEED);
  rotator.setAcceleration(ACCEL);
  rotator.setTarget(rotSteps, RELATIVE);

  while (rotator.tick()) {
    if(!mover.tick())
      break;
    if (movingDown && digitalRead(PIN_LIM_DOWN) == HIGH) {
      mover.brake();
      rotator.brake();
      return false;
    }
  }
  return true;
}

void runMultiLayerMode(const int turnsArray[], int totalLayers, int activeBtnPin, int activeLedPin) {
  allLedsOff();
  digitalWrite(activeLedPin, HIGH);
  mover.enable();
  mover.reset();
  rotator.enable();
  rotator.reset();

  for (int layer = 0; layer < totalLayers; layer++) {
    long dir = (layer % 2 == 0) ? DIR_SIGN : -DIR_SIGN;
    bool movingDown = (dir * DIR_SIGN < 0);
    
    if (layer > 0 && BACKLASH > 0) {
      long backlashSteps = dir * ((long)BACKLASH * STEPS_PER_REV) / SCREW_PITCH;
      if (!moveCarriageOnly(backlashSteps, movingDown)) {
        abortEmergency();
        return;
      }
    }

    digitalWrite(activeLedPin, HIGH);
    if (!moveRelative(turnsArray[layer], dir, movingDown)) {
      abortEmergency();
      return;
    }

    if (layer < totalLayers - 1) {
      waitForContinue(activeBtnPin, activeLedPin);
    }
  }

  finishCycle(activeLedPin);
}
void loop() {

  if (!isHomed || digitalRead(PIN_LIM_DOWN) == HIGH) {
    digitalWrite(PIN_LED_ALARM, (millis() / 300) % 2);
  } else {
    digitalWrite(PIN_LED_ALARM, LOW);
  }
  if (isPressed(PIN_BTN_PROG_1)) {
    if (!isHomed || digitalRead(PIN_LIM_DOWN) == HIGH) {
      blinkDenied();
    } else {
      runMultiLayerMode(UNIFORM_TURNS, LAYERS, PIN_BTN_PROG_1, PIN_LED_PROG_1);
    }
  }
  if (isPressed(PIN_BTN_PROG_2))
  {
    digitalWrite(PIN_LED_PROG_2, HIGH);
    delay(500);
  }
  else
    digitalWrite(PIN_LED_PROG_2, LOW);
  if (isPressed(PIN_BTN_PROG_3))
  {
    digitalWrite(PIN_LED_PROG_3, HIGH);
    delay(500);
  }
  else
    digitalWrite(PIN_LED_PROG_3, LOW);
}
