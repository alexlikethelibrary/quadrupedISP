#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>


Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define CH1 D3
#define CH2 D6
#define CH3 D1
#define CH4 D0
#define I2C_SDA D4
#define I2C_SCL D5
#define S1A 0
#define S1B 1
#define S1C 2
#define S2A 13
#define S2B 14
#define S2C 15
#define S3A 8
#define S3B 9
#define S3C 10
#define S4A 4
#define S4B 5
#define S4C 6


#define S_FREQ 50
#define S_MIN 150
#define S_MAX 600
#define S1A_HOME 45
#define S1B_HOME 90
#define S1C_HOME 90
#define S2A_HOME 45
#define S2B_HOME 90
#define S2C_HOME 90
#define S3A_HOME 45
#define S3B_HOME 90
#define S3C_HOME 90
#define S4A_HOME 45
#define S4B_HOME 90
#define S4C_HOME 90
#define S1A_DIR 1
#define S1B_DIR 1
#define S1C_DIR 1
#define S2A_DIR 1
#define S2B_DIR 1
#define S2C_DIR -1
#define S3A_DIR 1
#define S3B_DIR 1
#define S3C_DIR -1
#define S4A_DIR 1
#define S4B_DIR 1
#define S4C_DIR 1

#define StickSensitivity 60
#define DiagonalTolerance 5
#define GaitSensitivity 80
#define ResetSensitivity 80
#define RESET_HOLD_TIME 12000
#define RESET_OFF_TIME 500

// Gait Parameters
#define WALK_A_LIFT 20
#define WALK_B_LIFT 20
#define WALK_C_STEP 15
#define WALK_C_TURN 15
#define WALK_SPEED 250
#define TROT_A_LIFT 20
#define TROT_B_LIFT 20
#define TROT_C_STEP 15
#define TROT_C_TURN 15
#define TROT_SPEED 200

// did not add these to new code
bool walkingEnabled = false;
bool neutralEnabled = false;
bool trotEnabled = false;
bool receiverArmed = false;
bool pcaReady = false;
bool resetArmed = false;
bool resetTimerActive = false;

unsigned long resetStartTime = 0;


// Motor channel arrays
const int motorA[4] = {
  S1A, S2A, S3A, S4A
};

const int motorB[4] = {
  S1B, S2B, S3B, S4B
};

const int motorC[4] = {
  S1C, S2C, S3C, S4C
};


// Motor home arrays
const int homeA[4] = {
  S1A_HOME, S2A_HOME, S3A_HOME, S4A_HOME
};

const int homeB[4] = {
  S1B_HOME, S2B_HOME, S3B_HOME, S4B_HOME
};

const int homeC[4] = {
  S1C_HOME, S2C_HOME, S3C_HOME, S4C_HOME
};


// Motor direction arrays
const int dirA[4] = {
  S1A_DIR, S2A_DIR, S3A_DIR, S4A_DIR
};
const int dirB[4] = {
  S1B_DIR, S2B_DIR, S3B_DIR, S4B_DIR
};

const int dirC[4] = {
  S1C_DIR, S2C_DIR, S3C_DIR, S4C_DIR
};


// Current C motor offsets
float cOffset[4] = {0, 0, 0, 0};


// Walking sequence: 1, 3, 2, 4
const int walkSequence[4] = {0, 2, 1, 3};


// Trotting sequence: (1, 3), (2, 4)
const int trotSequence[2][2] = {
  {0, 2},
  {1, 3}
};


// Movement commands
enum Movement {
  NEUTRAL,
  FORWARD,
  BACKWARD,
  RIGHT,
  LEFT
};


Movement activeMovement = NEUTRAL;


// Gait variables
int gaitPhase = 0;
int gaitStage = 0;

bool activeTrot = false;
bool stopping = false;

bool lifted[4] = {
  false, false, false, false
};

unsigned long stageStart = 0;
unsigned long lastSerialPrint = 0;


// Read FS2A receiver channel
int readChannel(int pin, bool &valid) {

  unsigned long pulse = pulseIn(
    pin, HIGH, 30000
  );

  if (pulse < 900 || pulse > 2100) {
    valid = false;
    return 0;
  }

  valid = true;

  return constrain(
    map(pulse, 1000, 2000, -100, 100),
    -100,
    100
  );
}


// Convert servo angle to PCA9685 pulse
int angleToPulse(float angle) {

  angle = constrain(angle, 0.0f, 180.0f);

  return round(
    S_MIN + (angle / 180.0f) * (S_MAX - S_MIN)
  );
}


// Set individual servo angle
void setServoAngle(int ch, float angle) {

  if (!pcaReady) {
    return;
  }

  int pulse = angleToPulse(angle);

  pwm.setPWM(ch, 0, pulse);
}


// Disable all PCA9685 PWM outputs
void disableAllServos() {

  if (!pcaReady) {
    return;
  }

  for (int ch = 0; ch < 16; ch++) {
    pwm.setPWM(ch, 0, 4096);
  }
}


// Return all motors to calibrated home
void setAllNeutral() {

  for (int leg = 0; leg < 4; leg++) {

    setServoAngle(motorA[leg], homeA[leg]);
    setServoAngle(motorB[leg], homeB[leg]);
    setServoAngle(motorC[leg], homeC[leg]);

    cOffset[leg] = 0;
    lifted[leg] = false;
  }
}


// Lift individual leg
void liftLeg(int leg, int aLift, int bLift) {

  setServoAngle(
    motorA[leg],
    homeA[leg] + aLift * dirA[leg]
  );

  setServoAngle(
    motorB[leg],
    homeB[leg] + bLift * dirB[leg]
  );

  lifted[leg] = true;
}


// Lower individual leg
void lowerLeg(int leg) {

  setServoAngle(motorA[leg], homeA[leg]);
  setServoAngle(motorB[leg], homeB[leg]);

  lifted[leg] = false;
}


// Set C motor relative to calibrated home
void setLegC(int leg, float offset) {

  cOffset[leg] = offset;

  setServoAngle(
    motorC[leg],
    homeC[leg] + offset
  );
}

// takes in x and y of joystick, returns state
// Determine movement from joystick position
// refactored heavily into new statemachine method
Movement getMovement(int x, int y) {

  // Forward
  if (y > StickSensitivity &&
      y > abs(x) + DiagonalTolerance) {

    return FORWARD;
  }

  // Backward
  else if (y < -StickSensitivity &&
           -y > abs(x) + DiagonalTolerance) {

    return BACKWARD;
  }

  // Right
  else if (x > StickSensitivity &&
           x > abs(y) + DiagonalTolerance) {

    return RIGHT;
  }

  // Left
  else if (x < -StickSensitivity &&
           -x > abs(y) + DiagonalTolerance) {

    return LEFT;
  }

  return NEUTRAL;
}


// Determine C motor swing direction
int getSwingDirection(int leg, Movement movement) {

  if (movement == FORWARD) {
    return dirC[leg];
  }

  else if (movement == BACKWARD) {
    return -dirC[leg];
  }

  else if (movement == RIGHT) {
    return -1;
  }

  else if (movement == LEFT) {
    return 1;
  }

  return 0;
}


// Determine C motor step size
int getStepSize(Movement movement, bool trot) {

  if (movement == FORWARD ||
      movement == BACKWARD) {

    return trot ? TROT_C_STEP : WALK_C_STEP;
  }

  return trot ? TROT_C_TURN : WALK_C_TURN;
}


// Determine whether a leg is swinging
bool isSwingLeg(int leg) {

  if (activeTrot) {

    return leg == trotSequence[gaitPhase][0] ||
           leg == trotSequence[gaitPhase][1];
  }

  return leg == walkSequence[gaitPhase];
}


// Lift the active leg or diagonal pair
void liftSwingLegs() {

  int aLift = activeTrot ?
    TROT_A_LIFT : WALK_A_LIFT;

  int bLift = activeTrot ?
    TROT_B_LIFT : WALK_B_LIFT;

  for (int leg = 0; leg < 4; leg++) {

    if (isSwingLeg(leg)) {
      liftLeg(leg, aLift, bLift);
    }
  }
}


// Swing lifted legs and push with grounded legs
void moveSwingLegs() {

  int stepSize = getStepSize(
    activeMovement,
    activeTrot
  );

  int supportPhases = activeTrot ? 1 : 3;

  float pushIncrement =
    (2.0f * stepSize) / supportPhases;

  for (int leg = 0; leg < 4; leg++) {

    int direction = getSwingDirection(
      leg,
      activeMovement
    );

    // Move lifted legs to swing endpoint
    if (isSwingLeg(leg)) {

      setLegC(
        leg,
        stepSize * direction
      );
    }

    // Move grounded legs incrementally
    else {

      float nextOffset =
        cOffset[leg] - pushIncrement * direction;

      nextOffset = constrain(
        nextOffset,
        -(float)stepSize,
        (float)stepSize
      );

      setLegC(leg, nextOffset);
    }
  }
}


// Lower all currently lifted legs
void lowerSwingLegs() {

  for (int leg = 0; leg < 4; leg++) {

    if (lifted[leg]) {
      lowerLeg(leg);
    }
  }
}


// Non-blocking gait controller
void updateGait(Movement movement, bool trot) {

  unsigned long now = millis();

  // Wait for legs to finish lowering
  if (stopping) {

    int phaseDelay = activeTrot ?
      TROT_SPEED : WALK_SPEED;

    if (now - stageStart < phaseDelay) {
      return;
    }

    stopping = false;
    activeMovement = NEUTRAL;

    gaitPhase = 0;
    gaitStage = 0;
  }


  // Stop locomotion
  if (movement == NEUTRAL) {

    if (activeMovement != NEUTRAL) {

      lowerSwingLegs();

      stopping = true;
      stageStart = now;
    }

    return;
  }


  // Start new gait
  if (activeMovement == NEUTRAL) {

    activeMovement = movement;
    activeTrot = trot;

    gaitPhase = 0;
    gaitStage = 0;
  }


  int phaseDelay = activeTrot ?
    TROT_SPEED : WALK_SPEED;


  // Stage 0 - Lift
  if (gaitStage == 0) {

    // Change gait or direction between steps
    if (movement != activeMovement ||
        trot != activeTrot) {

      activeMovement = movement;
      activeTrot = trot;

      gaitPhase = 0;
    }

    liftSwingLegs();

    stageStart = now;
    gaitStage = 1;
  }
  // Stage 1 - Swing and push
  else if (gaitStage == 1 &&
           now - stageStart >= phaseDelay) {

    moveSwingLegs();

    stageStart = now;
    gaitStage = 2;
  }
  // Stage 2 - Lower
  else if (gaitStage == 2 &&
           now - stageStart >= phaseDelay) {
    lowerSwingLegs();
    stageStart = now;
    gaitStage = 3;
  }
  // Stage 3 - Advance to next leg or pair
  else if (gaitStage == 3 &&
           now - stageStart >= phaseDelay) {
    gaitPhase++;
    int totalPhases = activeTrot ? 2 : 4;
    if (gaitPhase >= totalPhases) {
      gaitPhase = 0;
    }
    gaitStage = 0;
  }
}


// Walking movement functions
void walkForward() {
  updateGait(FORWARD, false);
}

void walkBackward() {
  updateGait(BACKWARD, false);
}

void walkRight() {
  updateGait(RIGHT, false);
}

void walkLeft() {
  updateGait(LEFT, false);
}


// Trotting movement functions
void trotForward() {
  updateGait(FORWARD, true);
}

void trotBackward() {
  updateGait(BACKWARD, true);
}

void trotRight() {
  updateGait(RIGHT, true);
}

void trotLeft() {
  updateGait(LEFT, true);
}


// Restart controller and PWM signals
void resetSystem() {
  Serial.println("SYSTEM RESET INITIATED");
  receiverArmed = false;
  resetArmed = false;
  resetTimerActive = false;
  // Ensure lifted legs are commanded down
  if (walkingEnabled && pcaReady) {
    lowerSwingLegs();
    delay(500);
  }
  // Disable all PCA9685 PWM outputs
  disableAllServos();
  Serial.println("PWM SIGNALS DISABLED");
  delay(RESET_OFF_TIME);
  Serial.println("RESTARTING XIAO ESP32-S3");
  Serial.flush();
  ESP.restart();
}
// Check CH4 manual reset command
bool checkReset(int ch4, bool validReceiver) {
  // Cancel reset if receiver signal is lost
  if (!validReceiver) {

    resetTimerActive = false;
    resetArmed = false;
    resetStartTime = 0;

    return false;
  }
  // Arm reset when CH4 is released
  if (ch4 <= ResetSensitivity) {

    resetArmed = true;
    resetTimerActive = false;
    resetStartTime = 0;

    return false;
  }
  // Prevent repeated resets after reboot
  if (!resetArmed) {
    return true;
  }
  // Start reset countdown
  if (!resetTimerActive) {
    resetTimerActive = true;
    resetStartTime = millis();
    Serial.println("RESET COUNTDOWN STARTED");
  }
  // Restart after continuous 12-second hold
  if (millis() - resetStartTime >= RESET_HOLD_TIME) {
    resetSystem();
  }
  return true;
}


// Print movement to Serial Monitor
void printMovement(Movement movement) {
  switch (movement) {
    case FORWARD:
      Serial.print("FORWARD");
      break;
    case BACKWARD:
      Serial.print("BACKWARD");
      break;
    case RIGHT:
      Serial.print("RIGHT");
      break;
    case LEFT:
      Serial.print("LEFT");
      break;
    default:
      Serial.print("NEUTRAL");
      break;
  }
}


// System initialization
void setup() {
  Serial.begin(115200);
  // Receiver initialization
  pinMode(CH1, INPUT);
  pinMode(CH2, INPUT);
  pinMode(CH3, INPUT);
  pinMode(CH4, INPUT);
  // I2C initialization
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  // PCA9685 initialization
  if (!pwm.begin()) {
    Serial.println("PCA9685 NOT DETECTED");
    return;
  }
  pwm.setPWMFreq(S_FREQ);
  pcaReady = true;
  delay(10);
  // Disable all PWM outputs initially
  disableAllServos();
  // Reset all motors to calibrated home
  if (neutralEnabled || walkingEnabled) {
    setAllNeutral();
    delay(1000);
    Serial.println("HOME POSITION COMMANDED");
  }
  Serial.println("QUADRUPED INITIALIZED");
  Serial.println("WAITING FOR NEUTRAL CONTROLS");
}
// Main control loop
void loop() {
  bool validCH1;
  bool validCH2;
  bool validCH3;
  bool validCH4;
  // Read receiver channels
  int ch1 = readChannel(CH1, validCH1);
  int ch2 = readChannel(CH2, validCH2);
  int ch3 = readChannel(CH3, validCH3);
  int ch4 = readChannel(CH4, validCH4);
  // Validate receiver signals
  bool receiverValid =
    validCH1 &&
    validCH2 &&
    validCH3 &&
    validCH4;
  // Check manual reset command
  bool resetRequested = checkReset(
    ch4,
    receiverValid
  );
  // Select walking or trotting gait
  trotEnabled = ch3 > GaitSensitivity;
  // Determine directional command
  Movement movement = getMovement(ch1, ch2);
  // Stop if receiver signal is lost
  // or manual reset is requested
  if (!receiverValid || resetRequested) {

    receiverArmed = false;
    movement = NEUTRAL;
  }
  // Require neutral controls before arming
  else if (!receiverArmed &&
           abs(ch1) <= StickSensitivity &&
           abs(ch2) <= StickSensitivity &&
           ch3 <= GaitSensitivity &&
           ch4 <= ResetSensitivity) {

    receiverArmed = true;
  }
  // Serial Monitor diagnostics
  if (millis() - lastSerialPrint >= 250) {

    Serial.print("CH1: ");
    Serial.print(ch1);

    Serial.print(" | CH2: ");
    Serial.print(ch2);

    Serial.print(" | CH3: ");
    Serial.print(ch3);

    Serial.print(" | CH4: ");
    Serial.print(ch4);

    Serial.print(" | GAIT: ");
    Serial.print(trotEnabled ? "TROT" : "WALK");

    Serial.print(" | COMMAND: ");
    printMovement(movement);

    Serial.print(" | RX: ");
    Serial.print(receiverValid ? "OK" : "LOST");

    Serial.print(" | ARMED: ");
    Serial.print(receiverArmed ? "YES" : "NO");
    if (resetTimerActive) {

      unsigned long elapsed =
        millis() - resetStartTime;

      Serial.print(" | RESET: ");
      Serial.print(elapsed / 1000.0, 1);

      Serial.print(" / ");
      Serial.print(RESET_HOLD_TIME / 1000);

      Serial.print(" s");
    }

    Serial.println();

    lastSerialPrint = millis();
  }
  if (!walkingEnabled || !pcaReady) {
    delay(20);
    return;
  }
  // Receiver and reset safety lock
  if (!receiverValid ||
      !receiverArmed ||
      resetRequested) {

    updateGait(NEUTRAL, false);

    return;
  }
  if (movement == FORWARD) {

    if (trotEnabled) {
      trotForward();
    }
    else {
      walkForward();
    }
  }
  else if (movement == BACKWARD) {

    if (trotEnabled) {
      trotBackward();
    }
    else {
      walkBackward();
    }
  }
  else if (movement == RIGHT) {

    if (trotEnabled) {
      trotRight();
    }
    else {
      walkRight();
    }
  }
  else if (movement == LEFT) {

    if (trotEnabled) {
      trotLeft();
    }
    else {
      walkLeft();
    }
  }
  else {
    updateGait(NEUTRAL, false);
  }
}