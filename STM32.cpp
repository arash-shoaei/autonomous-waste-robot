/*
  waste robot arm firmware

  this runs on the stm32 that controls the three arm stepper motors,
  the wrist stepper, and the gripper servo.

  what it does:
    - when it boots up it runs a homing routine that slowly moves each
      joint toward its limit switch to find the zero position
    - it listens for movement commands from the raspberry pi over usb serial
    - it moves all four motors with smooth acceleration using accelstepper
    - when all motors finish moving it sends "DONE" back to the pi
      so the pi knows the arm actually reached the target position

  serial commands it understands:
    S,<base steps>,<shoulder steps>,<elbow steps>,<wrist steps>,E
      move the arm to these absolute step positions
    G,OPEN,E  or  G,CLOSE,E
      open or close the gripper servo
    H,E
      run the homing routine again

  what it sends back:
    HOMED   — homing finished, all joints are at zero
    DONE    — all motors stopped at their target positions
    ERR     — something was wrong with the command

  required library:
    AccelStepper by Mike McCauley
    install from arduino ide: tools > manage libraries > search AccelStepper
*/

#include <AccelStepper.h>
#include <Servo.h>


// =============================================================
//  PIN ASSIGNMENTS
//  verify all of these with the mechatronics team before uploading
//  the wrist pins (PA6, PA7, PB6) are guesses and need confirming
// =============================================================
const int STEP_BASE      = PA0;   const int DIR_BASE      = PA1;   // verify
const int STEP_SHOULDER  = PA2;   const int DIR_SHOULDER  = PA3;   // verify
const int STEP_ELBOW     = PA4;   const int DIR_ELBOW     = PA5;   // verify
const int STEP_WRIST     = PA6;   const int DIR_WRIST     = PA7;   // guess — verify

const int LIMIT_BASE     = PB3;   // verify
const int LIMIT_SHOULDER = PB4;   // verify
const int LIMIT_ELBOW    = PB5;   // verify
const int LIMIT_WRIST    = PB6;   // guess — verify

const int SERVO_PIN      = PB0;   // verify


// =============================================================
//  GRIPPER ANGLES
//  adjust if the gripper opens too wide or crushes the object
// =============================================================
const int OPEN_ANGLE  = 0;
const int CLOSE_ANGLE = 90;


// =============================================================
//  MOTOR SPEED AND ACCELERATION
//  these are starting values — tune them on the real robot
//  start slow and increase until movement looks smooth
//  if a motor stalls or makes grinding noises the speed is too high
//  if the arm jerks violently the acceleration is too high
//  shoulder carries the most weight so keep its values the lowest
// =============================================================
const float SPEED_BASE      = 800.0;    // steps per second — tune
const float SPEED_SHOULDER  = 600.0;    // steps per second — tune (heaviest)
const float SPEED_ELBOW     = 800.0;    // steps per second — tune
const float SPEED_WRIST     = 1000.0;   // steps per second — tune (lightest)

const float ACCEL_BASE      = 300.0;    // steps per second squared — tune
const float ACCEL_SHOULDER  = 200.0;    // steps per second squared — tune (keep low)
const float ACCEL_ELBOW     = 300.0;    // steps per second squared — tune
const float ACCEL_WRIST     = 400.0;    // steps per second squared — tune

const float HOMING_SPEED    = 200.0;    // slow speed used during homing


// =============================================================
//  MOTOR AND SERVO OBJECTS
// =============================================================
AccelStepper motorBase    (AccelStepper::DRIVER, STEP_BASE,     DIR_BASE);
AccelStepper motorShoulder(AccelStepper::DRIVER, STEP_SHOULDER, DIR_SHOULDER);
AccelStepper motorElbow   (AccelStepper::DRIVER, STEP_ELBOW,    DIR_ELBOW);
AccelStepper motorWrist   (AccelStepper::DRIVER, STEP_WRIST,    DIR_WRIST);
Servo gripperServo;


// =============================================================
//  SERIAL INPUT BUFFER
//  we read one character at a time so we never block
// =============================================================
const int BUF_SIZE = 80;
char      inputBuffer[BUF_SIZE];
int       bufferPos = 0;


// forward declarations
void runHoming();
void waitForAllMotors();
void handleStepperCommand(const char* cmd);
void handleGripperCommand(const char* cmd);


// =============================================================
//  SETUP
// =============================================================
void setup() {
  Serial.begin(115200);

  // limit switches use the internal pull-up resistor
  // they read HIGH normally and LOW when the joint hits the switch
  pinMode(LIMIT_BASE,     INPUT_PULLUP);
  pinMode(LIMIT_SHOULDER, INPUT_PULLUP);
  pinMode(LIMIT_ELBOW,    INPUT_PULLUP);
  pinMode(LIMIT_WRIST,    INPUT_PULLUP);

  // configure each motor with its speed and acceleration limits
  motorBase.setMaxSpeed(SPEED_BASE);         motorBase.setAcceleration(ACCEL_BASE);
  motorShoulder.setMaxSpeed(SPEED_SHOULDER); motorShoulder.setAcceleration(ACCEL_SHOULDER);
  motorElbow.setMaxSpeed(SPEED_ELBOW);       motorElbow.setAcceleration(ACCEL_ELBOW);
  motorWrist.setMaxSpeed(SPEED_WRIST);       motorWrist.setAcceleration(ACCEL_WRIST);

  gripperServo.attach(SERVO_PIN);
  gripperServo.write(OPEN_ANGLE);   // start with gripper open

  // find zero position for all joints before accepting any commands
  runHoming();
}


// =============================================================
//  MAIN LOOP
// =============================================================
void loop() {
  // keep all four motors stepping (this must run every loop iteration)
  motorBase.run();
  motorShoulder.run();
  motorElbow.run();
  motorWrist.run();

  // read incoming serial one character at a time
  // we never call Serial.readStringUntil() because that blocks everything
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      // end of command — process what we received
      inputBuffer[bufferPos] = '\0';
      bufferPos = 0;

      if (inputBuffer[0] != '\0') {
        if      (strncmp(inputBuffer, "S,", 2) == 0) { handleStepperCommand(inputBuffer); }
        else if (strncmp(inputBuffer, "G,", 2) == 0) { handleGripperCommand(inputBuffer); }
        else if (strncmp(inputBuffer, "H,", 2) == 0) { runHoming();                       }
        else                                          { Serial.println("ERR");             }
      }
    }
    else {
      // keep adding characters to the buffer
      if (bufferPos < BUF_SIZE - 1) {
        inputBuffer[bufferPos++] = c;
      }
      else {
        // buffer overflow — something went wrong, reset
        bufferPos = 0;
        Serial.println("ERR");
      }
    }
  }
}


// =============================================================
//  GRIPPER
// =============================================================
void handleGripperCommand(const char* cmd) {
  if      (strstr(cmd, "OPEN")  != NULL) { gripperServo.write(OPEN_ANGLE);  }
  else if (strstr(cmd, "CLOSE") != NULL) { gripperServo.write(CLOSE_ANGLE); }
}


// =============================================================
//  STEPPER MOVEMENT
//  receives "S,<base>,<shoulder>,<elbow>,<wrist>,E"
//  moves all four motors to those absolute step positions
//  waits until they all physically stop then sends "DONE"
// =============================================================
void handleStepperCommand(const char* cmd) {
  const char* pos = cmd + 2;   // skip the "S," prefix
  char* next;

  long base     = strtol(pos,  &next, 10); if (*next != ',') { Serial.println("ERR"); return; }
  long shoulder = strtol(next+1, &next, 10); if (*next != ',') { Serial.println("ERR"); return; }
  long elbow    = strtol(next+1, &next, 10); if (*next != ',') { Serial.println("ERR"); return; }
  long wrist    = strtol(next+1, &next, 10); if (*next != ',') { Serial.println("ERR"); return; }

  motorBase.moveTo(base);
  motorShoulder.moveTo(shoulder);
  motorElbow.moveTo(elbow);
  motorWrist.moveTo(wrist);

  // block here until all motors stop — this is safe because the
  // raspberry pi is waiting for DONE before sending another command
  waitForAllMotors();

  // tell the raspberry pi the arm physically reached the target
  // the state machine will not close the gripper until it receives this
  Serial.println("DONE");
}


// =============================================================
//  HOMING ROUTINE
//  moves each joint slowly toward its limit switch
//  when the switch triggers, that position becomes zero
//  we home in order: wrist first (safest) then elbow, shoulder, base
// =============================================================
void runHoming() {

  motorWrist.setMaxSpeed(HOMING_SPEED);
  motorWrist.move(-100000);
  while (digitalRead(LIMIT_WRIST) == HIGH) { motorWrist.run(); }
  motorWrist.stop();
  motorWrist.setCurrentPosition(0);
  motorWrist.setMaxSpeed(SPEED_WRIST);

  motorElbow.setMaxSpeed(HOMING_SPEED);
  motorElbow.move(-100000);
  while (digitalRead(LIMIT_ELBOW) == HIGH) { motorElbow.run(); }
  motorElbow.stop();
  motorElbow.setCurrentPosition(0);
  motorElbow.setMaxSpeed(SPEED_ELBOW);

  motorShoulder.setMaxSpeed(HOMING_SPEED);
  motorShoulder.move(-100000);
  while (digitalRead(LIMIT_SHOULDER) == HIGH) { motorShoulder.run(); }
  motorShoulder.stop();
  motorShoulder.setCurrentPosition(0);
  motorShoulder.setMaxSpeed(SPEED_SHOULDER);

  motorBase.setMaxSpeed(HOMING_SPEED);
  motorBase.move(-100000);
  while (digitalRead(LIMIT_BASE) == HIGH) { motorBase.run(); }
  motorBase.stop();
  motorBase.setCurrentPosition(0);
  motorBase.setMaxSpeed(SPEED_BASE);

  Serial.println("HOMED");
}


// =============================================================
//  WAIT FOR ALL MOTORS TO STOP
// =============================================================
void waitForAllMotors() {
  while (motorBase.distanceToGo()     != 0 ||
         motorShoulder.distanceToGo() != 0 ||
         motorElbow.distanceToGo()    != 0 ||
         motorWrist.distanceToGo()    != 0)
  {
    motorBase.run();
    motorShoulder.run();
    motorElbow.run();
    motorWrist.run();
  }
}
