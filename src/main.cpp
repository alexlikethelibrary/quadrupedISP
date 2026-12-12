#include <Wire.h>
#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>

// Camera code
#include "esp_camera.h"
#include <WiFi.h>
#include "esp_timer.h"
#include "img_converters.h"
#include "Arduino.h"
#include "fb_gfx.h"
#include "esp_http_server.h"

/* 
---------Camera Code Outline---------
Later alex issue

---------Motion Code Outline---------
Pin defs
State setup
Helper Functions for reading servo values
Helper functions for defining servo motion
Reset robot functions
Helper functions for running states
Checker function
Setup()
Loop()
*/

/*
---------Code description---------
Need to update!!
*/

// Camera code
const char* APssid = "esp32_quadisp";
const char* APpass = "pass1238";

#define PART_BOUNDARY "123456789000000000000987654321"

#define CAMERA_MODEL_XIAO_ESP32S3

// Choose which esp32 board and pinouts
#if defined(CAMERA_MODEL_XIAO_ESP32S3)
  #define PWDN_GPIO_NUM  -1
  #define RESET_GPIO_NUM -1
  #define XCLK_GPIO_NUM  10
  #define SIOD_GPIO_NUM  40
  #define SIOC_GPIO_NUM  39

  #define Y9_GPIO_NUM    48
  #define Y8_GPIO_NUM    11
  #define Y7_GPIO_NUM    12
  #define Y6_GPIO_NUM    14
  #define Y5_GPIO_NUM    16
  #define Y4_GPIO_NUM    18
  #define Y3_GPIO_NUM    17
  #define Y2_GPIO_NUM    15
  #define VSYNC_GPIO_NUM 38
  #define HREF_GPIO_NUM  47
  #define PCLK_GPIO_NUM  13

#else
  #error "Camera model not selected"
#endif

static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* _STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

httpd_handle_t stream_httpd = NULL;

static esp_err_t stream_handler(httpd_req_t *req){
  camera_fb_t * fb = NULL;
  esp_err_t res = ESP_OK;
  size_t _jpg_buf_len = 0;
  uint8_t * _jpg_buf = NULL;
  char * part_buf[64];

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if(res != ESP_OK){
    return res;
  }

  while(true){
    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      res = ESP_FAIL;
    } else {
        if(fb->format != PIXFORMAT_JPEG){
          bool jpeg_converted = frame2jpg(fb, 80, &_jpg_buf, &_jpg_buf_len);
          esp_camera_fb_return(fb);
          fb = NULL;
          if(!jpeg_converted){
            Serial.println("JPEG compression failed");
            res = ESP_FAIL;
          }
        } else {
          _jpg_buf_len = fb->len;
          _jpg_buf = fb->buf;
        }
    }
    if(res == ESP_OK){
      size_t hlen = snprintf((char *)part_buf, 64, _STREAM_PART, _jpg_buf_len);
      res = httpd_resp_send_chunk(req, (const char *)part_buf, hlen);
    }
    if(res == ESP_OK){
      res = httpd_resp_send_chunk(req, (const char *)_jpg_buf, _jpg_buf_len);
    }
    if(res == ESP_OK){
      res = httpd_resp_send_chunk(req, _STREAM_BOUNDARY, strlen(_STREAM_BOUNDARY));
    }
    if(fb){
      esp_camera_fb_return(fb);
      fb = NULL;
      _jpg_buf = NULL;
    } else if(_jpg_buf){
      free(_jpg_buf);
      _jpg_buf = NULL;
    }
    if(res != ESP_OK){
      break;
    }
    //Serial.printf("MJPG: %uB\n",(uint32_t)(_jpg_buf_len));
  }
  return res;
}

void startCameraServer(){
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 80;

  httpd_uri_t index_uri = {
    .uri       = "/",
    .method    = HTTP_GET,
    .handler   = stream_handler,
    .user_ctx  = NULL
  };
  
  //Serial.printf("Starting web server on port: '%d'\n", config.server_port);
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &index_uri);
  }
}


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
// Leg 1
#define S1A 0
#define S1B 1
#define S1C 2
// Leg 4
#define S2A 12
#define S2B 13
#define S2C 14
// Leg 3
#define S3A 8
#define S3B 9
#define S3C 10
// Leg 2
#define S4A 4
#define S4B 5
#define S4C 6

// Value definitions
// Servo reference values
#define S_FREQ 50
#define S_MIN 150
#define S_MAX 600
// Leg 1
#define S1A_HOME 95
#define S1B_HOME 85
#define S1C_HOME 50
// Leg 4
#define S2A_HOME 0
#define S2B_HOME 135//55
#define S2C_HOME 70
// Leg 3
#define S3A_HOME 70
#define S3B_HOME 75
#define S3C_HOME 75
// Leg 2
#define S4A_HOME 0
#define S4B_HOME 55//135
#define S4C_HOME 70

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

bool walkingEnabled = false;
bool neutralEnabled = false;
bool trotEnabled = false;
bool receiverArmed = false;
bool pcaReady = false;
bool resetArmed = false;
bool resetTimerActive = false;

unsigned long resetStartTime = 0;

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

// Gait variables
int gaitPhase = 0;
int gaitStage = 0;

bool activeTrot = false;
bool stopping = false;

bool lifted[4] = {false, false, false, false};

unsigned long stageStart = 0;
unsigned long lastSerialPrint = 0;

// Enumeration State Definition
enum SystemState {
  IDLE,
  FORWARD,
  BACKWARD,
  LEFT,
  RIGHT,
  RESET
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
  return constrain(map(pulse, 1000, 2000, -100, 100), -100, 100);
}

int angleToPulse(float angle) {
  angle = constrain(angle, 0.0f, 180.0f);
  return round(
    S_MIN + (angle / 180.0f) * (S_MAX - S_MIN)
  );
}

void setServoAngle(int ch, float angle) {
  if (!pcaReady) {return;}
  else {
    int pulse = angleToPulse(angle);
    pwm.setPWM(ch, 0, pulse);
  }
}

// Lower level helper trot and walk functions
// Used by main movement control function updateGait(), individual leg control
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

// Determine C motor swing direction
int getSwingDirection(int leg, SystemState movement) {
  if (movement == FORWARD) {return dirC[leg];}
  else if (movement == BACKWARD) {return -dirC[leg];}
  else if (movement == RIGHT) {return -1;}
  else if (movement == LEFT) {return 1;}
  return 0;
}

// Determine C motor step size
int getStepSize(SystemState movement, bool trot) {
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

  float pushIncrement = (2.0f * stepSize) / supportPhases;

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

// Disable all servos
void disableAllServos() {
  if (!pcaReady) {
    return;
  }

  for (int ch = 0; ch < 16; ch++) {
    pwm.setPWM(ch, 0, 4096);
  }
}

// High level helper trot and walk functions
// Main movement control function, uses lower level helpers 
// Needs proper function annotation
void updateGait(SystemState movement, bool trot) {
  unsigned long now = millis();

  // Wait for legs to finish lowering
  if (stopping) {
    int phaseDelay = activeTrot ?
      TROT_SPEED : WALK_SPEED;
    if (now - stageStart < phaseDelay) {
      return;
    }
    stopping = false;
    activeMovement = IDLE;
    gaitPhase = 0;
    gaitStage = 0;
  }
  // Stop locomotion
  if (movement == IDLE) {
    if (activeMovement != IDLE) {
      lowerSwingLegs();
      stopping = true;
      stageStart = now;
    }
    return;
  }

  // Start new gait
  if (activeMovement == IDLE) {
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
  else if (gaitStage == 1 && now - stageStart >= phaseDelay) {
    moveSwingLegs();

    stageStart = now;
    gaitStage = 2;
  }
  // Stage 2 - Lower
  else if (gaitStage == 2 && now - stageStart >= phaseDelay) {
    lowerSwingLegs();
    stageStart = now;
    gaitStage = 3;
  }
  // Stage 3 - Advance to next leg or pair
  else if (gaitStage == 3 && now - stageStart >= phaseDelay) {
    gaitPhase++;
    int totalPhases = activeTrot ? 2 : 4;
    if (gaitPhase >= totalPhases) {
      gaitPhase = 0;
    }
    gaitStage = 0;
  }
}

// Gait based on rx left stick values
// default is walking gait, defined in setup
// checks if trot is enabled, if not, walking gait
bool checkGaitTrot(int ch3Value) {
  return ch3Value > GaitSensitivity;
}

// Secondary movement control functions
// Called from state helpers, enters gait information into updateGait()
// Movement functions, calls checkGaitTrot to determine type fo motion
void moveForward(bool trot) { updateGait(FORWARD, trot); }
void moveBackward(bool trot) { updateGait(BACKWARD, trot); }
void moveRight(bool trot) { updateGait(RIGHT, trot); }
void moveLeft(bool trot) { updateGait(LEFT, trot); }

// State machine motion handlers
// Need format explaination for each -- double check they are properly called
void handleIdle(SystemState movement){
  if (movement == IDLE)
  {
    printf("Starting idle handler");
    updateGait(IDLE, false);
    // idle code
  }
  else return;
}

void handleForward(SystemState movement, bool trot){
  if (movement == FORWARD){
    printf("Starting forward handler");
    // print("Forward: handleForward"); //debugging
    moveForward(trot);
  }
  else {
    printf("exiting handleForward");
    return;
  }
}

void handleBack(SystemState movement, bool trot){
  if (movement == BACKWARD){
    printf("Starting backward handler");
    // print("Backawrd: handleBackward"); //debugging
    moveBackward(trot);
  }
  else {
    printf("exiting handleBackward");
    return;
  }
}

void handleLeft(SystemState movement, bool trot){
  if (movement == LEFT){
    printf("Starting left handler");
    moveLeft(trot);
  }
  else {
    printf("exiting handleLeft");
    return;
  }
}

void handleRight(SystemState movement, bool trot){
    if (movement == RIGHT){
    printf("Starting right handler");
    moveRight(trot);
  }
  else {
    printf("exiting handleRight");
    return;
  }
}

// Reset functions
// Restart controller and PWM signals
void handleReset(SystemState state, bool trot){
  if (state == RESET){
    printf("Starting reset handler");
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
  else {
    printf("exiting handleReset");
    return;
  }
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
    handleReset(RESET, false);
  }
  return true;
}

// checkers

// Motion state based on rx right stick values
// Checks if stick value is within assigned range and returns approproate state
SystemState checkMotionState(int x, int y, bool valid, bool armed, bool resetReq){
  if (!valid || !armed) {return IDLE;}
  // Stay safe in IDLE if signal is lost or unarmed
  if (resetReq) {return RESET;}
  if (y > StickSensitivity && y > abs(x) + DiagonalTolerance) { return FORWARD; }
  if (y < -StickSensitivity && -y > abs(x) + DiagonalTolerance) { return BACKWARD; }
  if (x < -StickSensitivity && -x > abs(y) + DiagonalTolerance) { return LEFT; }
  if (x > StickSensitivity && x > abs(y) + DiagonalTolerance) { return RIGHT; }
  return IDLE;
}

void printMovement(SystemState movement) {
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
  // Camera initialization
  delay(2000);
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  bool apOk = WiFi.softAP(APssid, APpass);

  camera_config_t cfg = {};
  cfg.ledc_channel = LEDC_CHANNEL_0; cfg.ledc_timer = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM; cfg.pin_d1 = Y3_GPIO_NUM;
  cfg.pin_d2 = Y4_GPIO_NUM; cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM; cfg.pin_d5 = Y7_GPIO_NUM;
  cfg.pin_d6 = Y8_GPIO_NUM; cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM; cfg.pin_pclk = PCLK_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM; cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM; cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn = PWDN_GPIO_NUM; cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 20000000; cfg.pixel_format = PIXFORMAT_JPEG;
  cfg.frame_size = psramFound() ? FRAMESIZE_VGA : FRAMESIZE_SVGA;
  cfg.jpeg_quality = 12; cfg.fb_count = psramFound() ? 2 : 1;

  if (esp_camera_init(&cfg) == ESP_OK && apOk) {
    Serial.print("Stream ready at http://");
    Serial.println(WiFi.softAPIP());
    startCameraServer();
  } else {
    Serial.println("Startup failed");
  }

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

  // 1. Check reset and gait
  bool resetRequested = checkReset(ch4, receiverValid);
  trotEnabled = checkGaitTrot(ch3);

  // 2. Arming safety logic
  if (!receiverValid || resetRequested) {
    receiverArmed = false;
  } else if (!receiverArmed &&
             abs(ch1) <= StickSensitivity &&
             abs(ch2) <= StickSensitivity &&
             ch3 <= GaitSensitivity &&
             ch4 <= ResetSensitivity) {
    receiverArmed = true;

    // Latch neutralEnabled permanently on first neutral detection and home the legs once
    if (!neutralEnabled) {
      neutralEnabled = true;
      if (pcaReady) {
        setAllNeutral();
        Serial.println("NEUTRAL ENABLED - HOME POSITION COMMANDED");
      }
    }
  }

  SystemState currentState = checkMotionState(ch1, ch2, receiverValid, receiverArmed, resetRequested);

  bool hasMovementInput = (currentState == FORWARD || currentState == BACKWARD ||currentState == LEFT || currentState == RIGHT);

  walkingEnabled = hasMovementInput || (activeMovement != IDLE) || stopping;

  if (walkingEnabled && pcaReady) {
    switch (currentState) {
      case IDLE:     handleIdle(currentState); break;
      case FORWARD:  handleForward(currentState, trotEnabled); break;
      case BACKWARD: handleBack(currentState, trotEnabled); break;
      case LEFT:     handleLeft(currentState, trotEnabled); break;
      case RIGHT:    handleRight(currentState, trotEnabled); break;
      case RESET:    handleReset(currentState, trotEnabled); break;
    }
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
    printMovement(currentState);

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
  // Camera delay
  delay(1000);
}