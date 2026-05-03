#include <Arduino.h>
#include <Servo.h>
#include <math.h>

// --- ROBOT DIMENSIONS (MEASURE THESE!) ---
const float L1 = 120.0; // Elbow Pivot to Wrist Pivot (mm)
const float L2 = 80.0;  // Wrist Pivot to Gripper Tip (mm)

// --- CALIBRATION ANGLES ---
// These are used for the MATH to know where "Horizontal" is.
// Even though we start at different angles, the math needs these reference points.
const int BASE_CENTER   = 97;  
const int ELBOW_FLAT    = 145; // Reference for horizontal
const int WRIST_FLAT    = 63;  // Reference for horizontal

const int CLAW_OPEN     = 30;
const int CLAW_CLOSED   = 180;

// --- PIN DEFINITIONS ---
const int PIN_BASE      = 3;
const int PIN_ELBOW     = 5;
const int PIN_WRIST     = 6;
const int PIN_CLAW      = 9;

Servo servoBase;
Servo servoElbow;
Servo servoWrist;
Servo servoClaw;

// --- SERIAL VARIABLES ---
String inputString = "";
boolean stringComplete = false;

// --- FUNCTION PROTOTYPES ---
void moveCraneTo(float x, float y);
void setClaw(int state);
void processCommand(String command);

void setup() {
  Serial.begin(9600);
  
  // Attach Servos
  servoBase.attach(PIN_BASE);
  servoElbow.attach(PIN_ELBOW);
  servoWrist.attach(PIN_WRIST);
  servoClaw.attach(PIN_CLAW);

  // --- INITIAL SAFE POSITIONS (Matches your request) ---
  servoBase.write(97);
  servoElbow.write(180); // Likely folded back or fully up
  servoWrist.write(0);   // Likely folded
  servoClaw.write(30);   // Open

  Serial.println("System Ready. Initial State: 97, 180, 0, 30.");
  Serial.println("Waiting for <M,x,y> or <C,s>...");
}

void loop() {
  // Listen for Serial Data
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n' || inChar == '>') {
      stringComplete = true;
    } else if (inChar == '<') {
      inputString = ""; 
    } else {
      inputString += inChar;
    }
  }

  // Process Packet
  if (stringComplete) {
    processCommand(inputString);
    inputString = "";
    stringComplete = false;
  }
}

// --- COMMAND PROCESSOR ---
void processCommand(String command) {
  char cmdType = command.charAt(0);
  
  if (cmdType == 'M') {
    // FORMAT: M,x,y (e.g. M,150,0)
    int firstComma = command.indexOf(',');
    int secondComma = command.indexOf(',', firstComma + 1);
    
    if (firstComma > 0 && secondComma > 0) {
      float x = command.substring(firstComma + 1, secondComma).toFloat();
      float y = command.substring(secondComma + 1).toFloat();
      moveCraneTo(x, y);
    }
  } 
  else if (cmdType == 'C') {
    // FORMAT: C,state (e.g. C,1)
    int comma = command.indexOf(',');
    if (comma > 0) {
      int state = command.substring(comma + 1).toInt();
      setClaw(state);
    }
  }
}

// --- INVERSE KINEMATICS ---
void moveCraneTo(float x, float y) {
  // 1. BASE
  float thetaBaseRad = atan2(y, x); 
  float thetaBaseDeg = thetaBaseRad * (180.0 / PI);
  int baseAngle = BASE_CENTER + thetaBaseDeg;

  // 2. REACH
  float totalDist = sqrt(x*x + y*y);
  float distForElbow = totalDist - L2;
  distForElbow = constrain(distForElbow, 0, L1);

  // 3. ELBOW
  float liftAngleRad = acos(distForElbow / L1);
  float liftAngleDeg = liftAngleRad * (180.0 / PI);
  int elbowAngle = ELBOW_FLAT - liftAngleDeg;

  // 4. WRIST (Compensation)
  int wristAngle = WRIST_FLAT + (ELBOW_FLAT - elbowAngle);

  // 5. ACTUATE
  servoBase.write(constrain(baseAngle, 0, 180));
  servoElbow.write(constrain(elbowAngle, 0, 180));
  servoWrist.write(constrain(wristAngle, 0, 180));

  Serial.print("Moved to: "); Serial.print(x); Serial.print(","); Serial.println(y);
}

void setClaw(int state) {
  if (state == 1) {
    servoClaw.write(CLAW_CLOSED);
    Serial.println("Claw Closed");
  } else {
    servoClaw.write(CLAW_OPEN);
    Serial.println("Claw Open");
  }
}