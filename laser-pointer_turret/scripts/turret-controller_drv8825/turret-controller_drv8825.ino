#include <AccelStepper.h>

// --- Configuration Parameters ---
const int STEPS_PER_REV = 200;         // Standard 1.8-degree stepper
const int MICROSTEPS = 16;             // Kept at 16x microstepping (match DIP switch setting)

// --- Independent Gear Ratios & Correction Factors per Motor ---
const float GEAR_REDUCTION_RATIO_1 = 3.0; // Gearbox ratio for Motor 1
const float CORRECTION_FACTOR_1    = 0.5;  // Fine-tune multiplier for Motor 1

const float GEAR_REDUCTION_RATIO_2 = 2.0; // Gearbox ratio for Motor 2 (Change as needed)
const float CORRECTION_FACTOR_2    = 0.5;  // Fine-tune multiplier for Motor 2

// --- Speed / Acceleration Limits ---
const float MAX_STEP_SPEED = 9000.0;   // Tripled from 3000.0 steps/sec

// --- Correct Pin Definitions (Gravity Dual DRV8825 Shield - DFRobot DRI0023) ---
#define M1_DIR_PIN     7
#define M1_STEP_PIN    6
#define M1_EN_PIN      8

#define M2_DIR_PIN     4
#define M2_STEP_PIN    5
#define M2_EN_PIN      12

// Initialize AccelStepper instances in DRIVER mode (Type 1: Step + Direction)
AccelStepper stepper1(AccelStepper::DRIVER, M1_STEP_PIN, M1_DIR_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, M2_STEP_PIN, M2_DIR_PIN);

// Tracking variable to know when motors are actively moving
bool motorsActive = false;

void setup() {
  // Start Serial communication
  Serial.begin(115200);

  // Configure Enable pins
  pinMode(M1_EN_PIN, OUTPUT);
  pinMode(M2_EN_PIN, OUTPUT);

  // Idle by default on boot: DRV8825 ENABLE is Active LOW, so HIGH disables/sleeps them
  digitalWrite(M1_EN_PIN, HIGH);
  digitalWrite(M2_EN_PIN, HIGH);

  // Set safe initial default limits to prevent sudden stalls on boot
  stepper1.setMaxSpeed(1500.0);
  stepper1.setAcceleration(1000.0);

  stepper2.setMaxSpeed(1500.0);
  stepper2.setAcceleration(1000.0);

  Serial.println("Gearbox Stepper Tester Ready (Motors idling by default).");
  Serial.println("Send single move: <motor> <angle_deg> <time_ms> (e.g., 2 90 3000)");
  Serial.println("Send dual move:   <motor> <angle> <time>; <motor> <angle> <time> (e.g., 1 90 2000; 2 180 3000)");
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

  // Auto-Idling Check: If motors were active and have finished all steps, disable them to prevent overheating
  if (motorsActive && stepper1.distanceToGo() == 0 && stepper2.distanceToGo() == 0) {
    // DRV8825 ENABLE is Active LOW. Setting HIGH puts drivers to sleep and cuts coil power.
    digitalWrite(M1_EN_PIN, HIGH);
    digitalWrite(M2_EN_PIN, HIGH);

    Serial.println("Moves complete. Motors disabled (idling) to prevent overheating.");
    motorsActive = false;
  }
}

// Helper function to parse an individual "<motor> <angle> <time_ms>" command string
bool parseMoveString(String cmdStr, int &motorId, float &angle, unsigned long &timeMs) {
  cmdStr.trim();
  int firstSpace = cmdStr.indexOf(' ');
  int secondSpace = cmdStr.indexOf(' ', firstSpace + 1);

  if (firstSpace == -1 || secondSpace == -1) {
    return false;
  }

  motorId = cmdStr.substring(0, firstSpace).toInt();
  angle = cmdStr.substring(firstSpace + 1, secondSpace).toFloat();
  timeMs = cmdStr.substring(secondSpace + 1).toInt();

  if (timeMs == 0 || (motorId != 1 && motorId != 2)) {
    return false;
  }
  return true;
}

// Helper function to execute a move for a specific motor
void executeMove(int motorId, float angle, unsigned long timeMs) {
  long targetSteps = 0;
  float timeSec = timeMs / 1000.0;
  float requiredSpeed = 0;

  // Wake up drivers (Active LOW)
  digitalWrite(M1_EN_PIN, LOW);
  digitalWrite(M2_EN_PIN, LOW);
  motorsActive = true;

  if (motorId == 1) {
    float stepsPerDegreeOutput = (float)(STEPS_PER_REV * MICROSTEPS * GEAR_REDUCTION_RATIO_1) / 360.0;
    targetSteps = round(angle * stepsPerDegreeOutput * CORRECTION_FACTOR_1);

    requiredSpeed = abs(targetSteps) / timeSec;
    if (requiredSpeed > MAX_STEP_SPEED) requiredSpeed = MAX_STEP_SPEED;

    stepper1.setMaxSpeed(requiredSpeed);
    stepper1.setAcceleration(requiredSpeed * 2.0);
    stepper1.move(targetSteps);

    Serial.print("Motor 1 -> Output Angle: "); Serial.print(angle);
    Serial.print(" deg, Time: "); Serial.print(timeMs); Serial.println(" ms");
  }
  else if (motorId == 2) {
    float stepsPerDegreeOutput = (float)(STEPS_PER_REV * MICROSTEPS * GEAR_REDUCTION_RATIO_2) / 360.0;
    targetSteps = round(angle * stepsPerDegreeOutput * CORRECTION_FACTOR_2);

    requiredSpeed = abs(targetSteps) / timeSec;
    if (requiredSpeed > MAX_STEP_SPEED) requiredSpeed = MAX_STEP_SPEED;

    stepper2.setMaxSpeed(requiredSpeed);
    stepper2.setAcceleration(requiredSpeed * 2.0);
    stepper2.move(targetSteps);

    Serial.print("Motor 2 -> Output Angle: "); Serial.print(angle);
    Serial.print(" deg, Time: "); Serial.print(timeMs); Serial.println(" ms");
  }
}

// Function to parse serial input and trigger motor movement, dual moves, or stopping
void parseCommand(String command) {
  // Check if it's a stop command
  if (command.startsWith("stop") || command.startsWith("STOP")) {
    int spaceIndex = command.indexOf(' ');
    if (spaceIndex == -1) {
      stepper1.stop();
      stepper2.stop();
      digitalWrite(M1_EN_PIN, HIGH);
      digitalWrite(M2_EN_PIN, HIGH);
      motorsActive = false;
      Serial.println("Stopping all motors and setting to idle.");
      return;
    }

    int motorId = command.substring(spaceIndex + 1).toInt();
    if (motorId == 1) {
      stepper1.stop();
      digitalWrite(M1_EN_PIN, HIGH);
      Serial.println("Stopping Motor 1 and setting to idle.");
    } else if (motorId == 2) {
      stepper2.stop();
      digitalWrite(M2_EN_PIN, HIGH);
      Serial.println("Stopping Motor 2 and setting to idle.");
    } else if (motorId == 0) {
      stepper1.stop();
      stepper2.stop();
      digitalWrite(M1_EN_PIN, HIGH);
      digitalWrite(M2_EN_PIN, HIGH);
      motorsActive = false;
      Serial.println("Stopping all motors and setting to idle.");
    } else {
      Serial.println("Error: Invalid motor ID for stop command.");
    }
    return;
  }

  // Check if it's a dual command containing a semicolon
  int semiIndex = command.indexOf(';');
  if (semiIndex != -1) {
    String part1 = command.substring(0, semiIndex);
    String part2 = command.substring(semiIndex + 1);

    int m1_id, m2_id;
    float m1_angle, m2_angle;
    unsigned long m1_time, m2_time;

    if (!parseMoveString(part1, m1_id, m1_angle, m1_time)) {
      Serial.println("Error: Invalid format in first part of dual command.");
      return;
    }

    if (!parseMoveString(part2, m2_id, m2_angle, m2_time)) {
      Serial.println("Error: Invalid format in second part of dual command.");
      return;
    }

    // Check if the same motor is commanded twice
    if (m1_id == m2_id) {
      Serial.print("Error: Cannot command the same motor (Motor ");
      Serial.print(m1_id);
      Serial.println(") twice in a dual command.");
      return;
    }

    // Execute both valid commands
    executeMove(m1_id, m1_angle, m1_time);
    executeMove(m2_id, m2_angle, m2_time);
    return;
  }

  // Otherwise, parse standard single move command: <motor> <angle> <time_ms>
  int motorId;
  float angle;
  unsigned long timeMs;

  if (!parseMoveString(command, motorId, angle, timeMs)) {
    Serial.println("Error: Invalid format. Use <motor> <angle> <time_ms>, 'cmd1; cmd2', or 'stop <motor>'");
    return;
  }

  executeMove(motorId, angle, timeMs);
}