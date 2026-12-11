#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define S_FREQ 50
#define S_MIN 150
#define S_MAX 600

#define NUM_LEGS 4
#define MOTORS_PER_LEG 3

// PCA9685 channel mapping per leg (skipping channels 3, 7, 11, 15)
const uint8_t servoChannels[NUM_LEGS][MOTORS_PER_LEG] = {
  {0, 1, 2},     // Leg 1
  {4, 5, 6},     // Leg 2
  {8, 9, 10},    // Leg 3
  {12, 13, 14}   // Leg 4
};

// Home positions from your calibration code
// Rows = Legs 1-4 | Columns = Motors A, B, C
// A starts from outside joint
int home[NUM_LEGS][MOTORS_PER_LEG] = {
  {95, 85, 50},  // Leg 1
  {10, 55, 50},  // Leg 2
  {70, 75, 75},  // Leg 3
  {0, 135, 70}   // Leg 4
};

// c rotates counterclock wise from top down
// b rotates down/in
// a rotates out

// Helper function to set angle on a specific PCA9685 channel
void setServoAngle(uint8_t channel, int angle) {
  angle = constrain(angle, 0, 180);
  int pulse = map(angle, 0, 180, S_MIN, S_MAX);
  pwm.setPWM(channel, 0, pulse);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pwm.begin();
  pwm.setPWMFreq(S_FREQ);
  delay(10);

  Serial.println("Moving all motors to HOME positions...");
  for (int leg = 0; leg < NUM_LEGS; leg++) {
    for (int motor = 0; motor < MOTORS_PER_LEG; motor++) {
      uint8_t channel = servoChannels[leg][motor];
      setServoAngle(channel, home[leg][motor]);
    }
  }
  delay(1500);  // Wait 1.5s for legs to settle before starting test

  Serial.println("Starting sequential +5 degree test...");
  for (int leg = 0; leg < NUM_LEGS; leg++) {
    for (int motor = 0; motor < MOTORS_PER_LEG; motor++) {
      uint8_t channel = servoChannels[leg][motor];
      int homeAngle = home[leg][motor];
      int testAngle = constrain(homeAngle + 15, 0, 180);

      // Print which motor is moving
      Serial.print("Testing S");
      Serial.print(leg + 1);
      Serial.print((char)('A' + motor));
      Serial.print(" (Channel ");
      Serial.print(channel);
      Serial.print("): ");
      Serial.print(homeAngle);
      Serial.print(" -> ");
      Serial.println(testAngle);

      // Move +5 degrees, hold, then return to home
      setServoAngle(channel, testAngle);
      delay(600);
      setServoAngle(channel, homeAngle);
      delay(2000);
    }
  }

  Serial.println("Test complete!");
}

void loop() {
  // Runs once in setup(). Press Reset on your board to run again.
}
