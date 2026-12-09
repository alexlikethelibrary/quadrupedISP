#include <Wire.h>
#include <Arduino.h>

/* 
Pin defs
Code Outline:
State setup
Helper Functions for reading servo values


Helper functions for running states
Checker function
Setup()
Loop()
*/

// For future adjustments, I think sofia can implement gaits by changing the checker to be reading imu values instead of the rx values
// For now it'll use the same inputs as original code, just with proper state implementation

// Pin Definitions -- Need to double check this for current setup
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
// Rx pins
#define CH1 D3
#define CH2 D6
#define CH3 D1
#define CH4 D0
// I2C
#define I2C_SDA D4
#define I2C_SCL D5
// Servos 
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

// Value definitions
// Servo reference values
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

// Servo directions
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

// Other reference constants
#define StickSensitivity 60
#define DiagonalTolerance 5
#define GaitSensitivity 80
#define ResetSensitivity 80
#define RESET_HOLD_TIME 12000
#define RESET_OFF_TIME 500

// Motor channel arrays
const int motorA[4] = {S1A, S2A, S3A, S4A};

const int motorB[4] = {S1B, S2B, S3B, S4B};

const int motorC[4] = {S1C, S2C, S3C, S4C};


// Motor home arrays
const int homeA[4] = {S1A_HOME, S2A_HOME, S3A_HOME, S4A_HOME};

const int homeB[4] = {S1B_HOME, S2B_HOME, S3B_HOME, S4B_HOME};

const int homeC[4] = {S1C_HOME, S2C_HOME, S3C_HOME, S4C_HOME};


// Motor direction arrays
const int dirA[4] = {S1A_DIR, S2A_DIR, S3A_DIR, S4A_DIR};

const int dirB[4] = {S1B_DIR, S2B_DIR, S3B_DIR, S4B_DIR};

const int dirC[4] = {S1C_DIR, S2C_DIR, S3C_DIR, S4C_DIR};

// Current C motor offsets
float cOffset[4] = {0, 0, 0, 0};

// Walking sequence: 1, 3, 2, 4
const int walkSequence[4] = {0, 2, 1, 3};

// Trotting sequence: (1, 3), (2, 4)
const int trotSequence[2][2] = {
  {0, 2},
  {1, 3}
};

// enumeration
enum SystemState {
  IDLE,
  FORWARD,
  BACKWARD,
  LEFT,
  RIGHT,
  RESET//,
  //WALK,
  //TROT
};

SystemState activeMovement = IDLE;

// Helper functions for reading servo values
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

int angleToPulse(float angle) {

  angle = constrain(angle, 0.0f, 180.0f);

  return round(
    S_MIN + (angle / 180.0f) * (S_MAX - S_MIN)
  );
}

void setServoAngle(int ch, float angle) {

  if (!pcaReady) {
    return;
  }

  int pulse = angleToPulse(angle);

  pwm.setPWM(ch, 0, pulse);
}

// Helper functions for running servo motion


// State machine motion handlers
void handleIdle(){
  if (motion_state == 0)
  {
    printf("Starting idle handler");
    print(motion_state);
    // idle code
  }
  
}

void handleReset(void){}

void handleForward(void){
  if (motion_state == 1){
    printf("Starting forward handler")
    print(motion_state);
    // code to go forward
    // use original code structure and motion functions
  }
  else {exit} //double check this is correct usage of exit command or if should be other command
}

void handleLeft(){}

void handleRight(){}

void handleBack(){}

// checkers
//Motion state based on rz right stick values
int checkMotionState(void){
  if (input == range1) {return 1}
  if (input == range2) {return 2}
  else {motion_state = 0; return 0}
}
/*
  if(checkMotionState = 1){handleFoward()}
  if(checkMotionState = 2){handleBack()}
  if(checkMotionState = 3){handleLeft()}
  if(checkMotionState = 4){handleRight()}
  if(checkMotionState = 5){handleReset()}
  else {handleIdle()}
*/

//Gait based on rx left stick values
void checkGaitType(void){
  if (input == range1) {gait = trot}
  else {gait = walk}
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

// Main loop
// This will be notably different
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

checkGaitType();

checkMotionState();
  // State Machine setup
}