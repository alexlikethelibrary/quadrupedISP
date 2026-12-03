#include <Arduino.h>

  // state definitions
  bool idle_state = true;
  bool forward_state = false;
  bool left_state = false;
  bool right_state = false;
  bool back_state = false;

  bool turn_left_state = false;
  bool turn_right_state = false;

  int motion_state;

void setup() {
  motion_state = 0;
  // put your setup code here, to run once:
  int result = myFunction(2, 3);
}

void loop() {
  // put your main code here, to run repeatedly:

  // State Machine setup

  if(checkMotionState = 1){handleFoward()}
  else {handleIdle()}

}

// checker
// enumeration
int checkMotionState(void){
  if (input == range1) {return 1}
  else {motion_state = 0; return 0}
}

// handlers
void handleIdle(){
  if (motion_state == 0)
  {
    printf("Starting idle handler");
    print(motion_state);
    /* idle code */
  }
  
}

void handleForward(void){
  if (motion_state == 1){
    printf("Starting forward handler")
    print(motion_state);
    // code to go forward
  }
}

void handleLeft(){}

void handleRight(){}

void handleBack(){}

void handleTurnLeft(){}

void handleTurnRight(){}

// put function definitions here:
int myFunction(int x, int y) {
  return x + y;
}