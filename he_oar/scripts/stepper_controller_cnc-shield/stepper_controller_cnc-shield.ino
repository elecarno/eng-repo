#include <AccelStepper.h>

// --- Configuration Parameters ---
const int STEPS_PER_REV = 200;         // Standard 1.8-degree stepper
const int MICROSTEPS = 16;             // Match TMC2209 hardware jumper setting (default 16)

// --- Independent Gear Ratios & Correction Factors per Motor ---
const float GEAR_REDUCTION_RATIO_1 = 35.0; // Gearbox ratio for Motor 1 (X-Axis)
const float CORRECTION_FACTOR_1    = 1.0;  // Fine-tune multiplier for Motor 1

const float GEAR_REDUCTION_RATIO_2 = 30.0; // Gearbox ratio for Motor 2 (Y-Axis)
const float CORRECTION_FACTOR_2    = 1.0;  // Fine-tune multiplier for Motor 2

const float GEAR_REDUCTION_RATIO_3 = 30.0; // Gearbox ratio for Motor 3 (Z-Axis)
const float CORRECTION_FACTOR_3    = 1.0;  // Fine-tune multiplier for Motor 3

// --- Arduino CNC Shield v3 Pin Definitions ---
// Note: CNC Shield v3 uses a single shared ENABLE pin (Digital 8) for all axes.
#define EN_PIN        8   

#define M1_STEP_PIN   2   // X-Axis Step
#define M1_DIR_PIN    5   // X-Axis Direction

#define M2_STEP_PIN   3   // Y-Axis Step
#define M2_DIR_PIN    6   // Y-Axis Direction

#define M3_STEP_PIN   4   // Z-Axis Step
#define M3_DIR_PIN    7   // Z-Axis Direction

// Initialize AccelStepper instances in DRIVER mode (Type 1: Step + Direction)
AccelStepper stepper1(AccelStepper::DRIVER, M1_STEP_PIN, M1_DIR_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, M2_STEP_PIN, M2_DIR_PIN);
AccelStepper stepper3(AccelStepper::DRIVER, M3_STEP_PIN, M3_DIR_PIN);

// Tracking variable to know when motors are actively moving
bool motorsActive = false;

void setup() {
  // Start Serial communication
  Serial.begin(115200);
  
  // Configure Common Enable pin
  pinMode(EN_PIN, OUTPUT);
  
  // Idle by default on boot: CNC Shield ENABLE is Active LOW, so HIGH disables them
  digitalWrite(EN_PIN, HIGH);

  // Set safe initial default limits to prevent sudden stalls on boot
  stepper1.setMaxSpeed(1500.0);
  stepper1.setAcceleration(1000.0);

  stepper2.setMaxSpeed(1500.0);
  stepper2.setAcceleration(1000.0);

  stepper3.setMaxSpeed(1500.0);
  stepper3.setAcceleration(1000.0);

  Serial.println("CNC Shield v3 TMC2209 3-Axis Tester Ready (Motors idling by default).");
  Serial.println("Send move command: <motor> <angle_deg> <time_ms> (e.g., 3 90 3000)");
  Serial.println("Send stop command: stop <motor> (e.g., stop 1, or stop 0 for all)");
}

void loop() {
  // Check for incoming serial commands
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    parseCommand(input);
  }

  // Must be called continuously in loop to execute position moves
  stepper1.run();
  stepper2.run();
  stepper3.run();

  // Auto-Idling Check: If motors were active and have finished all steps, disable them to prevent overheating
  if (motorsActive && stepper1.distanceToGo() == 0 && stepper2.distanceToGo() == 0 && stepper3.distanceToGo() == 0) {
    // Setting Pin 8 HIGH disables all drivers on the CNC Shield
    digitalWrite(EN_PIN, HIGH);
    
    Serial.println("Moves complete. Motors disabled (idling) to prevent overheating.");
    motorsActive = false;
  }
}

// Function to parse serial input and trigger motor movement or stopping
void parseCommand(String command) {
  // Check if it's a stop command
  if (command.startsWith("stop") || command.startsWith("STOP")) {
    int spaceIndex = command.indexOf(' ');
    if (spaceIndex == -1) {
      // Just "stop" entered -> stop all motors
      stepper1.stop();
      stepper2.stop();
      stepper3.stop();
      digitalWrite(EN_PIN, HIGH);
      motorsActive = false;
      Serial.println("Stopping all motors and setting to idle.");
      return;
    }
    
    int motorId = command.substring(spaceIndex + 1).toInt();
    if (motorId == 1) {
      stepper1.stop();
      Serial.println("Stopping Motor 1.");
    } else if (motorId == 2) {
      stepper2.stop();
      Serial.println("Stopping Motor 2.");
    } else if (motorId == 3) {
      stepper3.stop();
      Serial.println("Stopping Motor 3.");
    } else if (motorId == 0) {
      stepper1.stop();
      stepper2.stop();
      stepper3.stop();
      digitalWrite(EN_PIN, HIGH);
      motorsActive = false;
      Serial.println("Stopping all motors and setting to idle.");
      return;
    } else {
      Serial.println("Error: Invalid motor ID for stop command.");
      return;
    }

    // If all motors have finished moving, put drivers back to sleep
    if (stepper1.distanceToGo() == 0 && stepper2.distanceToGo() == 0 && stepper3.distanceToGo() == 0) {
      digitalWrite(EN_PIN, HIGH);
      motorsActive = false;
    }
    return;
  }

  // Otherwise, parse standard move command: <motor> <angle> <time_ms>
  int firstSpace = command.indexOf(' ');
  int secondSpace = command.indexOf(' ', firstSpace + 1);

  if (firstSpace == -1 || secondSpace == -1) {
    Serial.println("Error: Invalid format. Use <motor> <angle> <time_ms> or 'stop <motor>'");
    return;
  }

  int motorId = command.substring(0, firstSpace).toInt();
  float angle = command.substring(firstSpace + 1, secondSpace).toFloat();
  unsigned long timeMs = command.substring(secondSpace + 1).toInt();

  if (timeMs == 0) {
    Serial.println("Error: Time cannot be zero.");
    return;
  }

  long targetSteps = 0;
  float timeSec = timeMs / 1000.0;
  float requiredSpeed = 0;

  // Wake up all drivers before issuing a movement command (Active LOW)
  digitalWrite(EN_PIN, LOW);
  motorsActive = true;

  if (motorId == 1) {
    float stepsPerDegreeOutput = (float)(STEPS_PER_REV * MICROSTEPS * GEAR_REDUCTION_RATIO_1) / 360.0;
    targetSteps = round(angle * stepsPerDegreeOutput * CORRECTION_FACTOR_1);

    requiredSpeed = abs(targetSteps) / timeSec;
    if (requiredSpeed > 3000.0) requiredSpeed = 3000.0;

    stepper1.setMaxSpeed(requiredSpeed);
    stepper1.setAcceleration(requiredSpeed * 2.0);
    stepper1.move(targetSteps);
    
    Serial.print("Motor 1 (X) -> Output Angle: "); Serial.print(angle);
    Serial.print(" deg, Time: "); Serial.print(timeMs); Serial.println(" ms");
  } 
  else if (motorId == 2) {
    float stepsPerDegreeOutput = (float)(STEPS_PER_REV * MICROSTEPS * GEAR_REDUCTION_RATIO_2) / 360.0;
    targetSteps = round(angle * stepsPerDegreeOutput * CORRECTION_FACTOR_2);

    requiredSpeed = abs(targetSteps) / timeSec;
    if (requiredSpeed > 3000.0) requiredSpeed = 3000.0;

    stepper2.setMaxSpeed(requiredSpeed);
    stepper2.setAcceleration(requiredSpeed * 2.0);
    stepper2.move(targetSteps);
    
    Serial.print("Motor 2 (Y) -> Output Angle: "); Serial.print(angle);
    Serial.print(" deg, Time: "); Serial.print(timeMs); Serial.println(" ms");
  } 
  else if (motorId == 3) {
    float stepsPerDegreeOutput = (float)(STEPS_PER_REV * MICROSTEPS * GEAR_REDUCTION_RATIO_3) / 360.0;
    targetSteps = round(angle * stepsPerDegreeOutput * CORRECTION_FACTOR_3);

    requiredSpeed = abs(targetSteps) / timeSec;
    if (requiredSpeed > 3000.0) requiredSpeed = 3000.0;

    stepper3.setMaxSpeed(requiredSpeed);
    stepper3.setAcceleration(requiredSpeed * 2.0);
    stepper3.move(targetSteps);
    
    Serial.print("Motor 3 (Z) -> Output Angle: "); Serial.print(angle);
    Serial.print(" deg, Time: "); Serial.print(timeMs); Serial.println(" ms");
  }
  else {
    Serial.println("Error: Invalid motor ID. Use 1, 2, or 3.");
    // If no motors are active, keep drivers disabled
    if (stepper1.distanceToGo() == 0 && stepper2.distanceToGo() == 0 && stepper3.distanceToGo() == 0) {
      digitalWrite(EN_PIN, HIGH);
      motorsActive = false;
    }
  }
}