#include <AccelStepper.h>
#include <stdlib.h>
#include <math.h>

// --- Motor Parameters ---
const int STEPS_PER_REV = 200;         // 1.8-degree stepper
const int MICROSTEPS = 16;             // TMC2209 hardware jumper setting (default 16)
const float FULL_STEP_SCALE = STEPS_PER_REV * MICROSTEPS;

// --- Joint Gear Ratios ---
const float GEAR_REDUCTION_RATIO_1 = 3.0;
const float GEAR_REDUCTION_RATIO_2 = 2.0;

// --- Output Angle Limits (Degrees) ---
const float MIN_DEG_1 = -180.0f;
const float MAX_DEG_1 =  180.0f;
const float MIN_DEG_2 =  -45.0f;
const float MAX_DEG_2 =   45.0f;

// --- Speed / Acceleration Limits ---
const float MAX_STEP_SPEED = 9000.0f;
const float MAX_STEP_ACCEL = MAX_STEP_SPEED * 2.0f;

// --- Arduino CNC Shield v3 Pin Definitions ---
#define EN_PIN        8   // Shared enable pin (active LOW)

#define M1_STEP_PIN   2   // X-axis STEP
#define M1_DIR_PIN    5   // X-axis DIR

#define M2_STEP_PIN   3   // Y-axis STEP
#define M2_DIR_PIN    6   // Y-axis DIR

// Initialize AccelStepper instances in DRIVER mode (step + direction)
AccelStepper stepper1(AccelStepper::DRIVER, M1_STEP_PIN, M1_DIR_PIN);
AccelStepper stepper2(AccelStepper::DRIVER, M2_STEP_PIN, M2_DIR_PIN);

// Serial line buffer
const size_t LINE_BUF_SIZE = 64;
char lineBuf[LINE_BUF_SIZE];
size_t linePos = 0;

float clampFloat(float val, float minVal, float maxVal) {
  if (val < minVal) return minVal;
  if (val > maxVal) return maxVal;
  return val;
}

long degToSteps(float degrees, float gearRatio) {
  float motorSteps = (degrees / 360.0f) * FULL_STEP_SCALE * gearRatio;
  return lround(motorSteps);
}

void parseAndSetTargets(char* line) {
  char* commaPtr = strchr(line, ',');
  if (commaPtr == nullptr) {
    return;
  }

  *commaPtr = '\0';
  char* angle1Str = line;
  char* angle2Str = commaPtr + 1;

  while (*angle1Str == ' ' || *angle1Str == '\t') angle1Str++;
  while (*angle2Str == ' ' || *angle2Str == '\t') angle2Str++;

  if (*angle1Str == '\0' || *angle2Str == '\0') {
    return;
  }

  char* end1 = nullptr;
  char* end2 = nullptr;
  float deg1 = (float)strtod(angle1Str, &end1);
  float deg2 = (float)strtod(angle2Str, &end2);

  if (end1 == angle1Str || end2 == angle2Str) {
    return;
  }

  deg1 = clampFloat(deg1, MIN_DEG_1, MAX_DEG_1);
  deg2 = clampFloat(deg2, MIN_DEG_2, MAX_DEG_2);

  long target1 = degToSteps(deg1, GEAR_REDUCTION_RATIO_1);
  long target2 = degToSteps(deg2, GEAR_REDUCTION_RATIO_2);

  stepper1.moveTo(target1);
  stepper2.moveTo(target2);
}

void readSerialStream() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n') {
      lineBuf[linePos] = '\0';
      if (linePos > 0) {
        parseAndSetTargets(lineBuf);
      }
      linePos = 0;
    } else if (c != '\r') {
      if (linePos < LINE_BUF_SIZE - 1) {
        lineBuf[linePos++] = c;
      } else {
        linePos = 0;
      }
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  stepper1.setCurrentPosition(0);
  stepper2.setCurrentPosition(0);

  stepper1.setMaxSpeed(MAX_STEP_SPEED);
  stepper1.setAcceleration(MAX_STEP_ACCEL);

  stepper2.setMaxSpeed(MAX_STEP_SPEED);
  stepper2.setAcceleration(MAX_STEP_ACCEL);
}

void loop() {
  readSerialStream();
  stepper1.run();
  stepper2.run();
}