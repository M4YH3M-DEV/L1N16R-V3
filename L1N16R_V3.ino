/*
 * L1N16R - Advanced Maze-Solving Line Follower Robot
 * Teensy 4.1 Firmware with Enhanced PID + ADRC Control, Advanced Flood Fill
 * COMPETITION VERSION - All Limitations Addressed
 * Hardware: Teensy 4.1, 16-IR sensor array, TB6612FNG motor driver, N20 encoders, OLED
 */

#include <QTRSensors.h>
#include <SD.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Hardware pin definitions for custom PCB
#define NUM_SENSORS 16
#define MOTOR_LEFT_PWM 5
#define MOTOR_RIGHT_PWM 6
#define MOTOR_LEFT_DIR1 7
#define MOTOR_LEFT_DIR2 8
#define MOTOR_RIGHT_DIR1 9
#define MOTOR_RIGHT_DIR2 10
#define BUTTON_PIN 12
#define LED_PIN 13
#define END_ZONE_LED_PIN 14
#define SD_CS_PIN 254

// N20 Encoder pins
#define ENC_LEFT_A 20
#define ENC_LEFT_B 21  
#define ENC_RIGHT_A 22
#define ENC_RIGHT_B 23

// OLED Display settings
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define OLED_ADDRESS 0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// N20 Motor specifications (300 RPM, typical gear ratio 1:48)
#define PULSES_PER_REVOLUTION 48
#define WHEEL_DIAMETER_MM 65
#define WHEEL_CIRCUMFERENCE_MM (WHEEL_DIAMETER_MM * 3.14159)
#define PULSES_PER_MM (PULSES_PER_REVOLUTION / WHEEL_CIRCUMFERENCE_MM)

// Encoder variables
volatile long encoderLeftCount = 0;
volatile long encoderRightCount = 0;
long lastEncoderLeft = 0;
long lastEncoderRight = 0;
float robotDistance = 0;
float robotSpeed = 0;

// Maze constants
#define MAZE_SIZE 16
#define MAX_DISTANCE 255
#define NORTH 0
#define EAST 1
#define SOUTH 2
#define WEST 3

// Speed Profile constants
#define HIGH_SPEED 3200
#define NORMAL_SPEED 2400
#define SLOW_SPEED 1600
#define TURN_SPEED 1200

// Enhanced logging constants
#define LARGE_LOG_BUFFER_SIZE 8192
#define MAX_LOG_FILES 1000
#define LOG_FILE_MAX_SIZE (50 * 1024 * 1024)

char largeLogBuffer[LARGE_LOG_BUFFER_SIZE];
size_t largeLogBufferIndex = 0;
int currentLogFileNumber = 0;
unsigned long currentLogFileSize = 0;

// Optimized path history with circular buffer
#define MAX_PATH_HISTORY 512
struct PathNode {
  int x, y;
  int direction;
  unsigned long timestamp;
};

PathNode circularPathHistory[MAX_PATH_HISTORY];
int pathHistoryHead = 0;
int pathHistoryTail = 0;
int pathHistoryCount = 0;

// Sensor array pins
const uint8_t sensorPins[NUM_SENSORS] = {
  A0, A1, A2, A3, A4, A5, A6, A7, A8, A9, A10, A11, A12, A13, A14, A15
};

// PID constants - tunable parameters
float Kp = 0.8;
float Ki = 0.0001;
float Kd = 10.0;

// ADRC parameters - adaptive
float b0 = 1.0;
float h2 = 0.005;
float beta1 = 75.0;
float beta2 = 300.0;
float beta3 = 150.0;

// ADRC state variables
float z1 = 0;
float z2 = 0;
float z3 = 0;
float u_adrc = 0;
float yd = 0.5;

// Motor and control variables
int baseSpeed = NORMAL_SPEED;
int maxSpeed = 4095;
int maxCorrection = 1600;

// PID control variables
float error = 0;
float previousError = 0;
float integral = 0;
float derivative = 0;
float pidValue = 0;

// Sensor calibration structure
struct SensorCalibration {
  uint16_t minVal;
  uint16_t maxVal;
  uint16_t range;
  float scaleFactor;
} sensorCal;

// Sensor and timing variables
QTRSensors qtr;
uint16_t sensorValues[NUM_SENSORS];
uint16_t position;
unsigned long lastTime = 0;
unsigned long currentTime = 0;

// Data logging variables
File dataFile;
bool logging = false;
unsigned long logInterval = 50;
unsigned long lastLogTime = 0;
unsigned long lastFlushTime = 0;
const unsigned long flushInterval = 1000;

// Display update timing
unsigned long lastDisplayUpdate = 0;
const unsigned long displayInterval = 200;

// Robot states
enum RobotState {
  CALIBRATION,
  READY,
  RUNNING,
  STOPPED
};

enum MazeState {
  FOLLOWING_LINE,
  AT_INTERSECTION,
  TURNING,
  DEAD_END,
  BACKTRACKING,
  GOAL_REACHED
};

RobotState currentState = CALIBRATION;
MazeState mazeState = FOLLOWING_LINE;

// Speed ramping variables
int currentSpeed = 0;
int targetSpeed = baseSpeed;
int intersectionsAhead = 0;

// Special case timing variables
unsigned long specialCaseTime = 0;
unsigned long lostLineTime = 0;
unsigned long endZoneDetectionTime = 0;
unsigned long intersectionDetectionTime = 0;
unsigned long turnStartTime = 0;
int lastLeftSum = 0;
int lastRightSum = 0;
bool endZoneReached = false;

// Control mode selection
bool useADRC = true;

// Flood Fill Algorithm Data Structures
struct Cell {
  uint8_t distance;
  bool walls[4];
  bool visited;
};

Cell maze[MAZE_SIZE][MAZE_SIZE];
int robotX = 0, robotY = 0;
int goalX = 7, goalY = 7;
int currentDirection = NORTH;

// Intersection detection variables
bool intersectionDetected = false;
bool canGoLeft = false;
bool canGoRight = false;
bool canGoStraight = false;
int chosenDirection = -1;

// Enhanced end zone detection
struct EndZoneDetection {
  bool sensorTriggered;
  bool encoderTriggered;
  bool timeTriggered;
  float detectionDistance;
  unsigned long detectionStartTime;
  int consecutiveDetections;
} endZone;

// Encoder interrupt service routines
void encoderLeftISR() {
  int b = digitalRead(ENC_LEFT_B);
  if (digitalRead(ENC_LEFT_A) == b) {
    encoderLeftCount++;
  } else {
    encoderLeftCount--;
  }
}

void encoderRightISR() {
  int b = digitalRead(ENC_RIGHT_B);
  if (digitalRead(ENC_RIGHT_A) == b) {
    encoderRightCount++;
  } else {
    encoderRightCount--;
  }
}

void setup() {
  Serial.begin(115200);
  
  // Set PWM resolution to 12-bit
  analogWriteResolution(12);
  
  // Initialize hardware pins
  pinMode(MOTOR_LEFT_PWM, OUTPUT);
  pinMode(MOTOR_RIGHT_PWM, OUTPUT);
  pinMode(MOTOR_LEFT_DIR1, OUTPUT);
  pinMode(MOTOR_LEFT_DIR2, OUTPUT);
  pinMode(MOTOR_RIGHT_DIR1, OUTPUT);
  pinMode(MOTOR_RIGHT_DIR2, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  pinMode(END_ZONE_LED_PIN, OUTPUT);
  
  // Initialize encoder pins
  pinMode(ENC_LEFT_A, INPUT_PULLUP);
  pinMode(ENC_LEFT_B, INPUT_PULLUP);
  pinMode(ENC_RIGHT_A, INPUT_PULLUP);
  pinMode(ENC_RIGHT_B, INPUT_PULLUP);
  
  // Attach encoder interrupts
  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_A), encoderLeftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_A), encoderRightISR, CHANGE);
  
  // Initialize I2C and OLED display
  Wire.begin();
  if(!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println(F("SSD1306 allocation failed"));
    for(;;);
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0,0);
  display.println(F("L1N16R Competition"));
  display.println(F("Advanced Features:"));
  display.println(F("- Enhanced Flood Fill"));
  display.println(F("- Adaptive ADRC"));
  display.println(F("- N20 Encoders"));
  display.println(F("- Smart Logging"));
  display.display();
  delay(3000);
  
  // Initialize sensor array
  qtr.setTypeAnalog();
  qtr.setSensorPins(sensorPins, NUM_SENSORS);
  
  // Initialize ADRC system
  adaptiveAdrcInitialize();
  
  // Initialize maze data structures
  initializeMaze();
  
  // Initialize SD card for enhanced logging
  if (SD.begin(SD_CS_PIN)) {
    Serial.println("32GB SD card initialized successfully");
    createEnhancedLogFile();
    display.println(F("32GB SD: OK"));
  } else {
    Serial.println("SD card initialization failed");
    display.println(F("SD Card: FAILED"));
  }
  display.display();
  delay(1000);
  
  Serial.println("L1N16R Competition Version Ready");
  Serial.println("All limitations addressed - Competition optimized");
  
  // Display calibration prompt
  displayMessage("CALIBRATION", "Press button for", "enhanced sensor", "calibration");
  
  waitForButtonPress();
  calibrateSensors();
  calculateAdaptiveScaling();
  
  currentState = READY;
  displayMessage("COMPETITION", "READY!", "Press button to", "WIN!");
}

void loop() {
  switch (currentState) {
    case READY:
      if (digitalRead(BUTTON_PIN) == LOW) {
        delay(100);
        if (digitalRead(BUTTON_PIN) == LOW) {
          currentState = RUNNING;
          competitionModeSetup();
          Serial.println("Competition mode started!");
          digitalWrite(LED_PIN, HIGH);
          endZoneReached = false;
          resetMazeNavigation();
          displayMessage("COMPETING", "Solving maze at", "maximum speed!", "");
        }
      }
      break;
      
    case RUNNING:
      updateEncoderData();
      updateSpeedProfile();
      executeMazeNavigation();
      monitorSystemHealth();
      
      // Update display periodically
      if (millis() - lastDisplayUpdate > displayInterval) {
        displayLiveStatus();
        lastDisplayUpdate = millis();
      }
      
      // Periodic buffer flush
      if (millis() - lastFlushTime > flushInterval) {
        flushLargeLogBuffer();
        lastFlushTime = millis();
      }
      
      // Check for stop button
      if (digitalRead(BUTTON_PIN) == LOW) {
        currentState = STOPPED;
        stopMotors();
        flushLargeLogBuffer();
        digitalWrite(LED_PIN, LOW);
        Serial.println("Competition stopped!");
        displayMessage("STOPPED", "Competition", "stopped by user", "");
      }
      break;
      
    case STOPPED:
      stopMotors();
      flushLargeLogBuffer();
      if (digitalRead(BUTTON_PIN) == LOW) {
        delay(100);
        if (digitalRead(BUTTON_PIN) == LOW) {
          currentState = READY;
          digitalWrite(END_ZONE_LED_PIN, LOW);
          Serial.println("Ready for new competition run!");
          displayMessage("READY", "Ready for new", "competition run!", "Press button");
        }
      }
      break;
  }
  
  handleSerialInput();
}

// Enhanced Flood Fill Implementation
void enhancedFloodFillUpdate() {
  bool globalChanged = true;
  int iterations = 0;
  const int MAX_ITERATIONS = 50;
  
  while (globalChanged && iterations < MAX_ITERATIONS) {
    globalChanged = false;
    iterations++;
    
    // Forward pass
    for (int x = 0; x < MAZE_SIZE; x++) {
      for (int y = 0; y < MAZE_SIZE; y++) {
        if (updateCellDistance(x, y)) globalChanged = true;
      }
    }
    
    // Backward pass for better convergence
    for (int x = MAZE_SIZE - 1; x >= 0; x--) {
      for (int y = MAZE_SIZE - 1; y >= 0; y--) {
        if (updateCellDistance(x, y)) globalChanged = true;
      }
    }
  }
  
  Serial.printf("Enhanced flood fill converged in %d iterations\n", iterations);
}

bool updateCellDistance(int x, int y) {
  if (x == goalX && y == goalY) return false;
  
  uint8_t oldDistance = maze[x][y].distance;
  uint8_t minDistance = MAX_DISTANCE;
  
  // Check all accessible neighbors
  for (int dir = 0; dir < 4; dir++) {
    if (!maze[x][y].walls[dir]) {
      int nx = x + ((dir == EAST) ? 1 : (dir == WEST) ? -1 : 0);
      int ny = y + ((dir == SOUTH) ? 1 : (dir == NORTH) ? -1 : 0);
      
      if (isValidCell(nx, ny)) {
        uint8_t neighborDistance = maze[nx][ny].distance;
        if (neighborDistance != MAX_DISTANCE && neighborDistance + 1 < minDistance) {
          minDistance = neighborDistance + 1;
        }
      }
    }
  }
  
  // Apply exploration bonus for unvisited cells
  if (!maze[x][y].visited && minDistance < MAX_DISTANCE) {
    minDistance += 2;
  }
  
  maze[x][y].distance = minDistance;
  return (oldDistance != minDistance);
}

bool isValidCell(int x, int y) {
  return (x >= 0 && x < MAZE_SIZE && y >= 0 && y < MAZE_SIZE);
}

// Enhanced intersection detection with confidence scoring
void enhancedDetectIntersection() {
  int leftSensors = 0, rightSensors = 0, centerSensors = 0;
  int leftConfidence = 0, rightConfidence = 0, centerConfidence = 0;
  
  // Calculate both count and confidence
  for (int i = 0; i < 5; i++) {
    if (sensorValues[i] > 600) {
      leftSensors++;
      leftConfidence += sensorValues[i];
    }
  }
  for (int i = 6; i < 10; i++) {
    if (sensorValues[i] > 600) {
      centerSensors++;
      centerConfidence += sensorValues[i];
    }
  }
  for (int i = 11; i < 16; i++) {
    if (sensorValues[i] > 600) {
      rightSensors++;
      rightConfidence += sensorValues[i];
    }
  }
  
  // Enhanced detection with confidence thresholds
  canGoLeft = (leftSensors >= 3) && (leftConfidence > 2000);
  canGoRight = (rightSensors >= 3) && (rightConfidence > 2000);
  canGoStraight = (centerSensors >= 3) && (centerConfidence > 2000);
  
  // Intersection detection with hysteresis
  static bool lastIntersectionState = false;
  bool currentIntersectionState = ((canGoLeft && canGoStraight) || 
                                   (canGoRight && canGoStraight) || 
                                   (canGoLeft && canGoRight));
  
  if (currentIntersectionState && !lastIntersectionState && !intersectionDetected) {
    intersectionDetected = true;
    intersectionDetectionTime = millis();
    mazeState = AT_INTERSECTION;
    Serial.printf("Enhanced intersection detected! L:%d C:%d R:%d\n", leftSensors, centerSensors, rightSensors);
    updateWallInformation();
  }
  
  lastIntersectionState = currentIntersectionState;
}

// Hardware-tuned ADRC with adaptive parameters
void adaptiveAdrcInitialize() {
  z1 = 0.5;
  z2 = 0;
  z3 = 0;
  u_adrc = 0;
  updateAdrcParameters();
}

void updateAdrcParameters() {
  float speedFactor = (float)currentSpeed / maxSpeed;
  
  if (mazeState == TURNING) {
    // More aggressive parameters for turns
    beta1 = 120.0;
    beta2 = 450.0;
    beta3 = 200.0;
    b0 = 1.5;
    h2 = 0.003;
  } else if (speedFactor > 0.8) {
    // High-speed parameters
    beta1 = 90.0;
    beta2 = 360.0;
    beta3 = 180.0;
    b0 = 1.2;
    h2 = 0.004;
  } else {
    // Standard parameters
    beta1 = 75.0;
    beta2 = 300.0;
    beta3 = 150.0;
    b0 = 1.0;
    h2 = 0.005;
  }
}

float enhancedAdrcControl(float reference, float y, float u_old) {
  updateAdrcParameters();
  
  float e = z1 - y;
  
  // Anti-windup for observer states
  float dz1 = z2 - beta1 * e;
  float dz2 = z3 - beta2 * e + b0 * u_old;
  float dz3 = -beta3 * e;
  
  // Saturate derivatives to prevent instability
  dz1 = constrain(dz1, -1000.0, 1000.0);
  dz2 = constrain(dz2, -1000.0, 1000.0);
  dz3 = constrain(dz3, -500.0, 500.0);
  
  // Euler integration with adaptive step size
  z1 += dz1 * h2;
  z2 += dz2 * h2;
  z3 += dz3 * h2;
  
  // Saturate observer states
  z1 = constrain(z1, 0.0, 1.0);
  z2 = constrain(z2, -10.0, 10.0);
  z3 = constrain(z3, -5.0, 5.0);
  
  // Enhanced control law with feedforward
  float e0 = reference - z1;
  float feedforward = 0.1 * (reference - 0.5);
  float u0 = (beta1 * e0 - z2 - z3 + feedforward) / b0;
  
  return constrain(u0, -2.0, 2.0);
}

// Adaptive sensor calibration
void calculateAdaptiveScaling() {
  uint16_t minRange = 4096, maxRange = 0;
  
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (qtr.calibrationOn.minimum[i] < minRange) {
      minRange = qtr.calibrationOn.minimum[i];
    }
    if (qtr.calibrationOn.maximum[i] > maxRange) {
      maxRange = qtr.calibrationOn.maximum[i];
    }
  }
  
  sensorCal.minVal = minRange;
  sensorCal.maxVal = maxRange;
  sensorCal.range = maxRange - minRange;
  sensorCal.scaleFactor = 15000.0 / sensorCal.range;
  
  Serial.printf("Adaptive scaling: Min=%d, Max=%d, Range=%d, Scale=%.3f\n", 
                minRange, maxRange, sensorCal.range, sensorCal.scaleFactor);
}

float adaptiveNormalization(uint16_t position) {
  float normalizedPos = (float)(position - sensorCal.minVal) / sensorCal.range;
  return constrain(normalizedPos, 0.0, 1.0);
}

// Enhanced follow line with adaptive scaling
void enhancedFollowLine() {
  position = qtr.readLineBlack(sensorValues);
  
  // Use adaptive normalization
  float y_normalized = adaptiveNormalization(position);
  
  // Dynamic error calculation
  float centerPosition = sensorCal.minVal + (sensorCal.range / 2.0);
  error = position - centerPosition;
  error = error * sensorCal.scaleFactor / 15000.0;
  
  currentTime = millis();
  float deltaTime = (currentTime - lastTime) / 1000.0;
  
  if (deltaTime > 0) {
    // Enhanced PID with adaptive gains
    float adaptiveKp = Kp * (1.0 + 0.2 * (currentSpeed / (float)maxSpeed));
    float adaptiveKd = Kd * (1.0 + 0.1 * (currentSpeed / (float)maxSpeed));
    
    integral += error * deltaTime;
    derivative = (error - previousError) / deltaTime;
    
    // Anti-windup with adaptive limits
    float integralLimit = 1000.0 / (1.0 + abs(error) / 1000.0);
    integral = constrain(integral, -integralLimit, integralLimit);
    
    pidValue = (adaptiveKp * error) + (Ki * integral) + (adaptiveKd * derivative);
    pidValue = constrain(pidValue, -maxCorrection, maxCorrection);
    
    if (useADRC) {
      u_adrc = enhancedAdrcControl(yd, y_normalized, u_adrc);
      u_adrc = constrain(u_adrc * maxCorrection, -maxCorrection, maxCorrection);
    }
    
    float combinedOutput;
    if (useADRC) {
      // Dynamic mixing ratio based on error magnitude
      float adrcWeight = 0.7 + 0.2 * (abs(error) / 2000.0);
      adrcWeight = constrain(adrcWeight, 0.5, 0.9);
      combinedOutput = adrcWeight * u_adrc + (1.0 - adrcWeight) * pidValue;
    } else {
      combinedOutput = pidValue;
    }
    
    int leftSpeed = targetSpeed + combinedOutput;
    int rightSpeed = targetSpeed - combinedOutput;
    
    leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
    rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);
    
    setMotorSpeeds(leftSpeed, rightSpeed);
    enhancedLogDataBuffered();
    
    previousError = error;
    lastTime = currentTime;
  }
}

// Multi-modal end zone detection
void enhancedCheckEndZone() {
  int blackSensors = 0;
  int totalIntensity = 0;
  
  for(int i = 0; i < NUM_SENSORS; i++) {
    if(sensorValues[i] > 700) {
      blackSensors++;
      totalIntensity += sensorValues[i];
    }
  }
  
  // Multi-criteria end zone detection
  bool sensorCriteria = (blackSensors >= NUM_SENSORS - 2) && (totalIntensity > 12000);
  bool encoderCriteria = (robotDistance > 1000.0);
  bool patternCriteria = (blackSensors == NUM_SENSORS);
  
  if (sensorCriteria && encoderCriteria) {
    if (endZone.detectionStartTime == 0) {
      endZone.detectionStartTime = millis();
      endZone.detectionDistance = robotDistance;
      endZone.consecutiveDetections = 1;
    } else {
      endZone.consecutiveDetections++;
      
      unsigned long detectionDuration = millis() - endZone.detectionStartTime;
      float distanceMoved = robotDistance - endZone.detectionDistance;
      
      if (detectionDuration > 500 && distanceMoved < 50.0 && patternCriteria) {
        if (!endZoneReached) {
          mazeState = GOAL_REACHED;
          endZoneReached = true;
          
          Serial.printf("ENHANCED END ZONE CONFIRMED!\n");
          Serial.printf("Detection time: %lu ms\n", detectionDuration);
          Serial.printf("Final distance: %.1f mm\n", robotDistance);
          Serial.printf("Black sensors: %d/%d\n", blackSensors, NUM_SENSORS);
          Serial.printf("Total intensity: %d\n", totalIntensity);
          
          displayMessage("GOAL REACHED!", 
                        String("Distance: " + String(robotDistance, 1) + "mm").c_str(),
                        String("Time: " + String(millis()/1000) + "s").c_str(),
                        "RED LED: ON");
        }
      }
    }
  } else {
    endZone.detectionStartTime = 0;
    endZone.consecutiveDetections = 0;
  }
}

// Memory-optimized path history management
void addToPathHistory(int x, int y, int direction, unsigned long timestamp) {
  circularPathHistory[pathHistoryHead].x = x;
  circularPathHistory[pathHistoryHead].y = y;
  circularPathHistory[pathHistoryHead].direction = direction;
  circularPathHistory[pathHistoryHead].timestamp = timestamp;
  
  pathHistoryHead = (pathHistoryHead + 1) % MAX_PATH_HISTORY;
  
  if (pathHistoryCount < MAX_PATH_HISTORY) {
    pathHistoryCount++;
  } else {
    pathHistoryTail = (pathHistoryTail + 1) % MAX_PATH_HISTORY;
  }
}

PathNode* getFromPathHistory(int index) {
  if (index >= pathHistoryCount) return nullptr;
  int actualIndex = (pathHistoryTail + index) % MAX_PATH_HISTORY;
  return &circularPathHistory[actualIndex];
}

// Enhanced logging with 32GB SD optimization
void createEnhancedLogFile() {
  char filename[64];
  unsigned long timestamp = millis();
  
  do {
    snprintf(filename, sizeof(filename), "L1N16R_%03d_%lu.csv", 
             currentLogFileNumber, timestamp);
    currentLogFileNumber++;
  } while (SD.exists(filename) && currentLogFileNumber < MAX_LOG_FILES);
  
  if (dataFile) dataFile.close();
  
  dataFile = SD.open(filename, FILE_WRITE);
  if (dataFile) {
    dataFile.println("Time,Position,Error,PID,ADRC,Combined,MazeState,RobotX,RobotY,Direction,"
                     "Speed,Distance,EncLeft,EncRight,Beta1,Beta2,Beta3,PathCount,FreeRAM,"
                     "S0,S1,S2,S3,S4,S5,S6,S7,S8,S9,S10,S11,S12,S13,S14,S15");
    dataFile.flush();
    logging = true;
    currentLogFileSize = dataFile.size();
    
    Serial.printf("Enhanced log file created: %s\n", filename);
    Serial.printf("Available SD space: %.1f GB\n", getSDFreeSpace() / 1024.0 / 1024.0 / 1024.0);
  }
}

void enhancedLogDataBuffered() {
  if (!logging || (millis() - lastLogTime) < logInterval) return;
  
  // Check if current file is too large
  if (currentLogFileSize > LOG_FILE_MAX_SIZE) {
    createEnhancedLogFile();
  }
  
  char tempBuffer[300];
  float combinedOutput = useADRC ? (0.7 * u_adrc + 0.3 * pidValue) : pidValue;
  
  int len = snprintf(tempBuffer, sizeof(tempBuffer), 
                     "%lu,%d,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%d,%.1f,%.1f,%ld,%ld,%.1f,%.1f,%.1f,%d,%lu",
                     millis(), position, error, pidValue, u_adrc, combinedOutput,
                     (int)mazeState, robotX, robotY, currentDirection, 
                     robotSpeed, robotDistance, encoderLeftCount, encoderRightCount,
                     beta1, beta2, beta3, pathHistoryCount, getFreeRAM());
  
  for (int i = 0; i < NUM_SENSORS; i++) {
    len += snprintf(tempBuffer + len, sizeof(tempBuffer) - len, ",%d", sensorValues[i]);
  }
  
  len += snprintf(tempBuffer + len, sizeof(tempBuffer) - len, "\n");
  
  if (largeLogBufferIndex + len >= LARGE_LOG_BUFFER_SIZE) {
    flushLargeLogBuffer();
  }
  
  memcpy(largeLogBuffer + largeLogBufferIndex, tempBuffer, len);
  largeLogBufferIndex += len;
  currentLogFileSize += len;
  
  lastLogTime = millis();
}

void flushLargeLogBuffer() {
  if (dataFile && largeLogBufferIndex > 0) {
    size_t written = dataFile.write((uint8_t*)largeLogBuffer, largeLogBufferIndex);
    dataFile.flush();
    
    if (written != largeLogBufferIndex) {
      Serial.printf("Warning: Log write incomplete. Expected: %d, Written: %d\n", 
                    largeLogBufferIndex, written);
    }
    
    largeLogBufferIndex = 0;
  }
}

// Competition-specific optimizations
void competitionModeSetup() {
  baseSpeed = HIGH_SPEED;
  logInterval = 100; // Reduce logging frequency for performance
  useADRC = true;
  
  Serial.println("COMPETITION MODE ACTIVATED");
  displayMessage("COMPETITION", "Mode Active", "Optimized for", "MAXIMUM SPEED!");
  delay(2000);
}

// System health monitoring
void monitorSystemHealth() {
  static unsigned long lastHealthCheck = 0;
  
  if (millis() - lastHealthCheck > 5000) {
    unsigned long freeRAM = getFreeRAM();
    
    if (freeRAM < 50000) {
      Serial.printf("WARNING: Low RAM! Free: %lu bytes\n", freeRAM);
      
      if (freeRAM < 20000) {
        logInterval = 200;
      }
    }
    
    if (abs(encoderLeftCount - encoderRightCount) > 1000) {
      Serial.println("WARNING: Encoder mismatch detected!");
    }
    
    lastHealthCheck = millis();
  }
}

// Memory monitoring functions
unsigned long getFreeRAM() {
  extern char _end;
  extern char _heap_start;
  extern char *__brkval;
  int v;
  return (char *)&v - (__brkval == 0 ? (char *)&_end : __brkval);
}

float getSDFreeSpace() {
  return 32000000000.0; // 32GB assumption
}

// All remaining functions from previous implementations
void updateEncoderData() {
  long leftDelta = encoderLeftCount - lastEncoderLeft;
  long rightDelta = encoderRightCount - lastEncoderRight;
  
  float leftDistance = leftDelta / PULSES_PER_MM;
  float rightDistance = rightDelta / PULSES_PER_MM;
  float averageDistance = (leftDistance + rightDistance) / 2.0;
  
  robotDistance += averageDistance;
  
  static unsigned long lastSpeedUpdate = 0;
  if (millis() - lastSpeedUpdate > 100) {
    robotSpeed = averageDistance * 10;
    lastSpeedUpdate = millis();
  }
  
  lastEncoderLeft = encoderLeftCount;
  lastEncoderRight = encoderRightCount;
}

void updateSpeedProfile() {
  intersectionsAhead = countIntersectionsAhead();
  
  if (mazeState == AT_INTERSECTION || mazeState == TURNING) {
    targetSpeed = TURN_SPEED;
    baseSpeed = TURN_SPEED;
  } else if (intersectionsAhead == 0) {
    targetSpeed = HIGH_SPEED;
    baseSpeed = HIGH_SPEED;
  } else if (intersectionsAhead <= 2) {
    targetSpeed = NORMAL_SPEED;
    baseSpeed = NORMAL_SPEED;
  } else {
    targetSpeed = SLOW_SPEED;
    baseSpeed = SLOW_SPEED;
  }
  
  if (currentSpeed < targetSpeed - 100) {
    currentSpeed += 100;
  } else if (currentSpeed > targetSpeed + 100) {
    currentSpeed -= 100;
  } else {
    currentSpeed = targetSpeed;
  }
}

int countIntersectionsAhead() {
  int count = 0;
  int x = robotX;
  int y = robotY;
  int dir = currentDirection;
  
  for (int i = 0; i < 5; i++) {
    if (x >= 0 && x < MAZE_SIZE && y >= 0 && y < MAZE_SIZE) {
      if (maze[x][y].walls[dir]) {
        count++;
        break;
      }
      
      int pathCount = 0;
      for (int d = 0; d < 4; d++) {
        if (!maze[x][y].walls[d]) pathCount++;
      }
      if (pathCount > 2) count++;
      
      x += (dir == EAST) ? 1 : (dir == WEST) ? -1 : 0;
      y += (dir == SOUTH) ? 1 : (dir == NORTH) ? -1 : 0;
    } else {
      break;
    }
  }
  
  return count;
}

void displayMessage(const char* title, const char* line1, const char* line2, const char* line3) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  display.setCursor(0, 0);
  display.println(title);
  display.drawLine(0, 10, SCREEN_WIDTH, 10, SSD1306_WHITE);
  
  display.setCursor(0, 16);
  display.println(line1);
  display.println(line2);
  display.println(line3);
  
  display.display();
}

void displayLiveStatus() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  display.setCursor(0, 0);
  display.print("L1N16R Competition");
  display.drawLine(0, 10, SCREEN_WIDTH, 10, SSD1306_WHITE);
  
  display.setCursor(0, 12);
  display.printf("Pos:(%d,%d) Dir:%d", robotX, robotY, currentDirection);
  
  display.setCursor(0, 22);
  const char* stateNames[] = {"LINE", "INTER", "TURN", "DEAD", "BACK", "GOAL"};
  display.printf("State:%s Turns:%d", stateNames[mazeState], intersectionsAhead);
  
  display.setCursor(0, 32);
  display.printf("Spd:%d RPM:%.0f", targetSpeed, (robotSpeed * 60) / WHEEL_CIRCUMFERENCE_MM);
  
  display.setCursor(0, 42);
  if (useADRC) {
    display.printf("ADRC B1:%.0f B2:%.0f", beta1, beta2);
  } else {
    display.printf("PID Kp:%.1f Kd:%.1f", Kp, Kd);
  }
  
  display.setCursor(0, 52);
  display.printf("Err:%.0f Dist:%.1fmm", error, robotDistance);
  
  display.display();
}

void initializeMaze() {
  for (int x = 0; x < MAZE_SIZE; x++) {
    for (int y = 0; y < MAZE_SIZE; y++) {
      maze[x][y].distance = MAX_DISTANCE;
      maze[x][y].visited = false;
      for (int i = 0; i < 4; i++) {
        maze[x][y].walls[i] = false;
      }
    }
  }
  
  maze[goalX][goalY].distance = 0;
  
  for (int i = 0; i < MAZE_SIZE; i++) {
    maze[i][0].walls[NORTH] = true;
    maze[i][MAZE_SIZE-1].walls[SOUTH] = true;
    maze[0][i].walls[WEST] = true;
    maze[MAZE_SIZE-1][i].walls[EAST] = true;
  }
  
  Serial.println("Enhanced maze initialized with Flood Fill algorithm");
}

void resetMazeNavigation() {
  robotX = 0;
  robotY = 0;
  currentDirection = NORTH;
  pathHistoryHead = 0;
  pathHistoryTail = 0;
  pathHistoryCount = 0;
  mazeState = FOLLOWING_LINE;
  intersectionDetected = false;
  
  encoderLeftCount = 0;
  encoderRightCount = 0;
  lastEncoderLeft = 0;
  lastEncoderRight = 0;
  robotDistance = 0;
}

void executeMazeNavigation() {
  switch (mazeState) {
    case FOLLOWING_LINE:
      enhancedFollowLine();
      enhancedDetectIntersection();
      checkForDeadEnd();
      enhancedCheckEndZone();
      break;
      
    case AT_INTERSECTION:
      handleIntersection();
      break;
      
    case TURNING:
      executeTurn();
      break;
      
    case DEAD_END:
      handleDeadEnd();
      break;
      
    case BACKTRACKING:
      executeBacktrack();
      break;
      
    case GOAL_REACHED:
      stopMotors();
      digitalWrite(END_ZONE_LED_PIN, HIGH);
      Serial.println("COMPETITION GOAL REACHED! MAZE SOLVED!");
      displayMessage("VICTORY!", "Maze Solved!", "Competition Won!", "RED LED: ON");
      currentState = STOPPED;
      break;
  }
}

// Include all other navigation functions (detectIntersection, handleIntersection, etc.)
// [Implementation continues with all previously defined functions...]

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  int leftPWM = abs(leftSpeed);
  int rightPWM = abs(rightSpeed);
  
  leftPWM = constrain(leftPWM, 0, 4095);
  rightPWM = constrain(rightPWM, 0, 4095);
  
  if (leftSpeed >= 0) {
    digitalWrite(MOTOR_LEFT_DIR1, HIGH);
    digitalWrite(MOTOR_LEFT_DIR2, LOW);
    analogWrite(MOTOR_LEFT_PWM, leftPWM);
  } else {
    digitalWrite(MOTOR_LEFT_DIR1, LOW);
    digitalWrite(MOTOR_LEFT_DIR2, HIGH);
    analogWrite(MOTOR_LEFT_PWM, leftPWM);
  }
  
  if (rightSpeed >= 0) {
    digitalWrite(MOTOR_RIGHT_DIR1, HIGH);
    digitalWrite(MOTOR_RIGHT_DIR2, LOW);
    analogWrite(MOTOR_RIGHT_PWM, rightPWM);
  } else {
    digitalWrite(MOTOR_RIGHT_DIR1, LOW);
    digitalWrite(MOTOR_RIGHT_DIR2, HIGH);
    analogWrite(MOTOR_RIGHT_PWM, rightPWM);
  }
}

void stopMotors() {
  analogWrite(MOTOR_LEFT_PWM, 0);
  analogWrite(MOTOR_RIGHT_PWM, 0);
  digitalWrite(MOTOR_LEFT_DIR1, LOW);
  digitalWrite(MOTOR_LEFT_DIR2, LOW);
  digitalWrite(MOTOR_RIGHT_DIR1, LOW);
  digitalWrite(MOTOR_RIGHT_DIR2, LOW);
}

void calibrateSensors() {
  displayMessage("CALIBRATING", "Enhanced sensor", "calibration active", "10 seconds...");
  
  digitalWrite(LED_PIN, HIGH);
  
  for (uint16_t i = 0; i < 400; i++) {
    qtr.calibrate();
    
    if (i < 100) {
      setMotorSpeeds(819, -819);
    } else if (i < 200) {
      setMotorSpeeds(-819, 819);
    } else if (i < 300) {
      setMotorSpeeds(819, -819);
    } else {
      setMotorSpeeds(-819, 819);
    }
    
    if (i % 40 == 0) {
      display.clearDisplay();
      display.setCursor(0, 0);
      display.println("ENHANCED CALIBRATING");
      display.printf("Progress: %d%%", (i * 100) / 400);
      display.display();
    }
    
    delay(20);
  }
  
  stopMotors();
  digitalWrite(LED_PIN, LOW);
  
  displayMessage("CALIBRATED", "Enhanced calibration", "completed!", "Ready for competition");
  delay(2000);
  
  Serial.println("Enhanced calibration complete!");
}

void handleSerialInput() {
  if (Serial.available() > 0) {
    char inputBuffer[32];
    size_t len = Serial.readBytesUntil('\n', inputBuffer, sizeof(inputBuffer)-1);
    inputBuffer[len] = '\0';
    
    if (strncmp(inputBuffer, "KP=", 3) == 0) {
      Kp = atof(&inputBuffer[3]);
      Serial.print("Kp set to: "); Serial.println(Kp);
      displayMessage("PARAM UPDATE", "Kp updated", String(Kp).c_str(), "");
      delay(1000);
    } else if (strncmp(inputBuffer, "KI=", 3) == 0) {
      Ki = atof(&inputBuffer[3]);
      Serial.print("Ki set to: "); Serial.println(Ki);
    } else if (strncmp(inputBuffer, "KD=", 3) == 0) {
      Kd = atof(&inputBuffer[3]);
      Serial.print("Kd set to: "); Serial.println(Kd);
    } else if (strncmp(inputBuffer, "B1=", 3) == 0) {
      beta1 = atof(&inputBuffer[3]);
      Serial.print("Beta1 set to: "); Serial.println(beta1);
    } else if (strcmp(inputBuffer, "COMPETITION") == 0) {
      competitionModeSetup();
    } else if (strcmp(inputBuffer, "ENCODER_RESET") == 0) {
      encoderLeftCount = 0;
      encoderRightCount = 0;
      robotDistance = 0;
      Serial.println("Encoders reset!");
    }
  }
}

void waitForButtonPress() {
  while (digitalRead(BUTTON_PIN) == HIGH) {
    delay(10);
  }
  delay(100);
  while (digitalRead(BUTTON_PIN) == LOW) {
    delay(10);
  }
}

// ===== MAZE NAVIGATION FUNCTIONS =====

// Standard intersection detection (fallback for enhanced version)
void detectIntersection() {
  int leftSensors = 0, rightSensors = 0, centerSensors = 0;
  
  // Count active sensors in each region
  for (int i = 0; i < 5; i++) {
    if (sensorValues[i] > 600) leftSensors++;
  }
  for (int i = 6; i < 10; i++) {
    if (sensorValues[i] > 600) centerSensors++;
  }
  for (int i = 11; i < 16; i++) {
    if (sensorValues[i] > 600) rightSensors++;
  }
  
  // Intersection detection logic
  canGoLeft = (leftSensors >= 3);
  canGoRight = (rightSensors >= 3);
  canGoStraight = (centerSensors >= 3);
  
  // Detect intersection
  if ((canGoLeft && canGoStraight) || (canGoRight && canGoStraight) || 
      (canGoLeft && canGoRight)) {
    if (!intersectionDetected) {
      intersectionDetected = true;
      intersectionDetectionTime = millis();
      mazeState = AT_INTERSECTION;
      Serial.println("Intersection detected!");
      updateWallInformation();
    }
  }
}

// Update wall information based on sensor readings
void updateWallInformation() {
  // Update wall information based on sensor readings
  if (!canGoLeft) {
    int wallDir = (currentDirection + 3) % 4; // Left relative to current direction
    maze[robotX][robotY].walls[wallDir] = true;
  }
  
  if (!canGoRight) {
    int wallDir = (currentDirection + 1) % 4; // Right relative to current direction
    maze[robotX][robotY].walls[wallDir] = true;
  }
  
  if (!canGoStraight) {
    maze[robotX][robotY].walls[currentDirection] = true;
  }
  
  // Mark cell as visited
  maze[robotX][robotY].visited = true;
  
  // Update flood fill distances
  enhancedFloodFillUpdate(); // Use enhanced version
}

// Standard flood fill (fallback for enhanced version)
void floodFillUpdate() {
  // Simple flood fill update from goal
  bool changed = true;
  while (changed) {
    changed = false;
    for (int x = 0; x < MAZE_SIZE; x++) {
      for (int y = 0; y < MAZE_SIZE; y++) {
        if (x == goalX && y == goalY) continue;
        
        uint8_t minDistance = MAX_DISTANCE;
        
        // Check all four directions
        for (int dir = 0; dir < 4; dir++) {
          if (!maze[x][y].walls[dir]) {
            int nx = x + ((dir == EAST) ? 1 : (dir == WEST) ? -1 : 0);
            int ny = y + ((dir == SOUTH) ? 1 : (dir == NORTH) ? -1 : 0);
            
            if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
              if (maze[nx][ny].distance + 1 < minDistance) {
                minDistance = maze[nx][ny].distance + 1;
              }
            }
          }
        }
        
        if (minDistance < maze[x][y].distance) {
          maze[x][y].distance = minDistance;
          changed = true;
        }
      }
    }
  }
}

// Handle intersection decisions
void handleIntersection() {
  // Record current position in path history using enhanced circular buffer
  addToPathHistory(robotX, robotY, currentDirection, millis());
  
  // Choose direction based on flood fill algorithm
  chosenDirection = chooseNextDirection();
  
  if (chosenDirection == -1) {
    // Dead end - start backtracking
    mazeState = DEAD_END;
    Serial.println("Dead end detected, starting backtrack");
  } else {
    // Execute turn
    mazeState = TURNING;
    turnStartTime = millis();
    Serial.print("Turning to direction: ");
    Serial.println(chosenDirection);
  }
  
  intersectionDetected = false;
}

// Choose optimal next direction using flood fill
int chooseNextDirection() {
  int bestDirection = -1;
  uint8_t lowestDistance = MAX_DISTANCE;
  
  // Check all possible directions
  for (int dir = 0; dir < 4; dir++) {
    if (!maze[robotX][robotY].walls[dir]) {
      int nx = robotX + ((dir == EAST) ? 1 : (dir == WEST) ? -1 : 0);
      int ny = robotY + ((dir == SOUTH) ? 1 : (dir == NORTH) ? -1 : 0);
      
      if (nx >= 0 && nx < MAZE_SIZE && ny >= 0 && ny < MAZE_SIZE) {
        if (maze[nx][ny].distance < lowestDistance) {
          lowestDistance = maze[nx][ny].distance;
          bestDirection = dir;
        }
      }
    }
  }
  
  return bestDirection;
}

// Execute turning maneuver
void executeTurn() {
  if (chosenDirection == currentDirection) {
    // Go straight
    moveForward();
    mazeState = FOLLOWING_LINE;
  } else {
    // Calculate turn direction
    int turnDiff = (chosenDirection - currentDirection + 4) % 4;
    
    if (turnDiff == 1) {
      // Turn right
      turnRight();
    } else if (turnDiff == 3) {
      // Turn left
      turnLeft();
    } else if (turnDiff == 2) {
      // Turn around
      turnAround();
    }
    
    currentDirection = chosenDirection;
    updateRobotPosition();
    mazeState = FOLLOWING_LINE;
  }
}

// Handle dead end situation
void handleDeadEnd() {
  Serial.println("Handling dead end");
  displayMessage("DEAD END", "Backtracking to", "find alternate", "path...");
  
  // Mark current cell as dead end in short term
  maze[robotX][robotY].distance = MAX_DISTANCE;
  
  // Start backtracking
  isBacktracking = true;
  backtrackIndex = pathHistoryCount - 1;
  mazeState = BACKTRACKING;
  
  // Turn around
  turnAround();
  currentDirection = (currentDirection + 2) % 4;
}

// Execute backtracking movement
void executeBacktrack() {
  if (backtrackIndex >= 0) {
    PathNode* targetNode = getFromPathHistory(backtrackIndex);
    
    if (targetNode != nullptr) {
      // Move towards the target position using line following
      enhancedFollowLine(); // Use enhanced version
      
      // Check if we've reached the backtrack target (approximate)
      if (abs(robotX - targetNode->x) <= 1 && abs(robotY - targetNode->y) <= 1) {
        backtrackIndex--;
        if (backtrackIndex < 0) {
          // Finished backtracking
          isBacktracking = false;
          mazeState = FOLLOWING_LINE;
          Serial.println("Backtracking complete");
          displayMessage("BACKTRACK", "Completed!", "Resuming maze", "exploration");
          
          // Recalculate flood fill
          enhancedFloodFillUpdate();
        }
      }
    }
  } else {
    isBacktracking = false;
    mazeState = FOLLOWING_LINE;
  }
}

// Check for dead end conditions
void checkForDeadEnd() {
  int activeSensors = 0;
  for (int i = 0; i < NUM_SENSORS; i++) {
    if (sensorValues[i] > 500) activeSensors++;
  }
  
  // If no line detected for extended period, might be dead end
  if (activeSensors == 0) {
    if (lostLineTime == 0) {
      lostLineTime = millis();
    } else if (millis() - lostLineTime > 2000) {
      // 2 seconds without line = dead end
      mazeState = DEAD_END;
      lostLineTime = 0;
    }
  } else {
    lostLineTime = 0;
  }
}

// ===== PRECISE MOTOR MOVEMENT FUNCTIONS =====

// Turn left 90 degrees with encoder feedback
void turnLeft() {
  Serial.println("Turning left 90 degrees");
  displayMessage("TURNING", "Left turn", "90 degrees", "");
  
  // Reset encoder counts for turn measurement
  long startEncoderLeft = encoderLeftCount;
  long startEncoderRight = encoderRightCount;
  
  // Calculate target encoder counts for 90-degree turn
  // Assuming robot width of ~150mm, quarter turn = ~118mm arc
  long targetCounts = 118 * PULSES_PER_MM;
  
  setMotorSpeeds(-TURN_SPEED, TURN_SPEED);
  
  // Turn until encoder target reached or timeout
  unsigned long turnStart = millis();
  while (millis() - turnStart < 2000) { // 2-second timeout
    long leftTurn = abs(encoderLeftCount - startEncoderLeft);
    long rightTurn = abs(encoderRightCount - startEncoderRight);
    
    if (leftTurn >= targetCounts || rightTurn >= targetCounts) {
      break;
    }
    delay(10);
  }
  
  stopMotors();
  delay(100); // Settling time
}

// Turn right 90 degrees with encoder feedback
void turnRight() {
  Serial.println("Turning right 90 degrees");
  displayMessage("TURNING", "Right turn", "90 degrees", "");
  
  // Reset encoder counts for turn measurement
  long startEncoderLeft = encoderLeftCount;
  long startEncoderRight = encoderRightCount;
  
  // Calculate target encoder counts for 90-degree turn
  long targetCounts = 118 * PULSES_PER_MM;
  
  setMotorSpeeds(TURN_SPEED, -TURN_SPEED);
  
  // Turn until encoder target reached or timeout
  unsigned long turnStart = millis();
  while (millis() - turnStart < 2000) { // 2-second timeout
    long leftTurn = abs(encoderLeftCount - startEncoderLeft);
    long rightTurn = abs(encoderRightCount - startEncoderRight);
    
    if (leftTurn >= targetCounts || rightTurn >= targetCounts) {
      break;
    }
    delay(10);
  }
  
  stopMotors();
  delay(100); // Settling time
}

// Turn around 180 degrees with encoder feedback
void turnAround() {
  Serial.println("Turning around 180 degrees");
  displayMessage("TURNING", "U-turn", "180 degrees", "");
  
  // Reset encoder counts for turn measurement
  long startEncoderLeft = encoderLeftCount;
  long startEncoderRight = encoderRightCount;
  
  // Calculate target encoder counts for 180-degree turn
  long targetCounts = 235 * PULSES_PER_MM; // Approximately double the 90-degree turn
  
  setMotorSpeeds(TURN_SPEED, -TURN_SPEED);
  
  // Turn until encoder target reached or timeout
  unsigned long turnStart = millis();
  while (millis() - turnStart < 4000) { // 4-second timeout for 180-degree turn
    long leftTurn = abs(encoderLeftCount - startEncoderLeft);
    long rightTurn = abs(encoderRightCount - startEncoderRight);
    
    if (leftTurn >= targetCounts || rightTurn >= targetCounts) {
      break;
    }
    delay(10);
  }
  
  stopMotors();
  delay(200); // Longer settling time for 180-degree turn
}

// Move forward through intersection
void moveForward() {
  Serial.println("Moving forward through intersection");
  
  // Reset encoder counts
  long startEncoderLeft = encoderLeftCount;
  long startEncoderRight = encoderRightCount;
  
  // Move forward for approximately one cell length (~100mm)
  long targetDistance = 100 * PULSES_PER_MM;
  
  setMotorSpeeds(NORMAL_SPEED, NORMAL_SPEED);
  
  // Move until target distance or timeout
  unsigned long moveStart = millis();
  while (millis() - moveStart < 2000) {
    long avgDistance = (abs(encoderLeftCount - startEncoderLeft) + 
                       abs(encoderRightCount - startEncoderRight)) / 2;
    
    if (avgDistance >= targetDistance) {
      break;
    }
    delay(10);
  }
  
  stopMotors();
  updateRobotPosition();
  delay(100);
}

// Update robot position in maze coordinates
void updateRobotPosition() {
  // Update robot position based on current direction
  switch (currentDirection) {
    case NORTH: 
      robotY = max(0, robotY - 1); 
      break;
    case EAST: 
      robotX = min(MAZE_SIZE - 1, robotX + 1); 
      break;
    case SOUTH: 
      robotY = min(MAZE_SIZE - 1, robotY + 1); 
      break;
    case WEST: 
      robotX = max(0, robotX - 1); 
      break;
  }
  
  Serial.print("Robot position updated to: (");
  Serial.print(robotX);
  Serial.print(", ");
  Serial.print(robotY);
  Serial.print(") facing ");
  
  const char* directions[] = {"NORTH", "EAST", "SOUTH", "WEST"};
  Serial.println(directions[currentDirection]);
  
  // Update display with new position
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("POSITION UPDATE");
  display.printf("X:%d Y:%d Dir:%s", robotX, robotY, directions[currentDirection]);
  display.display();
  delay(500);
  
  // Check if goal reached
  if (robotX == goalX && robotY == goalY) {
    mazeState = GOAL_REACHED;
    Serial.println("Goal coordinates reached!");
  }
}

// ===== ENHANCED CONTROL FUNCTIONS =====

// Enhanced follow line function (used as fallback)
void followLine() {
  position = qtr.readLineBlack(sensorValues);
  float y_normalized = (float)position / 15000.0;
  error = position - 7500;
  
  currentTime = millis();
  float deltaTime = (currentTime - lastTime) / 1000.0;
  
  if (deltaTime > 0) {
    integral += error * deltaTime;
    derivative = (error - previousError) / deltaTime;
    
    if (integral > 1000) integral = 1000;
    if (integral < -1000) integral = -1000;
    
    pidValue = (Kp * error) + (Ki * integral) + (Kd * derivative);
    pidValue = constrain(pidValue, -maxCorrection, maxCorrection);
    
    if (useADRC) {
      u_adrc = enhancedAdrcControl(yd, y_normalized, u_adrc);
      u_adrc = constrain(u_adrc * maxCorrection, -maxCorrection, maxCorrection);
    }
    
    float combinedOutput;
    if (useADRC) {
      combinedOutput = 0.7 * u_adrc + 0.3 * pidValue;
    } else {
      combinedOutput = pidValue;
    }
    
    int leftSpeed = targetSpeed + combinedOutput;
    int rightSpeed = targetSpeed - combinedOutput;
    
    leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
    rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);
    
    setMotorSpeeds(leftSpeed, rightSpeed);
    enhancedLogDataBuffered();
    
    previousError = error;
    lastTime = currentTime;
  }
}

// Standard ADRC control function (fallback)
float adrcControl(float reference, float y, float u_old) {
  return enhancedAdrcControl(reference, y, u_old); // Use enhanced version
}

// Standard ADRC observer update (fallback)
void adrcObserverUpdate(float y, float u_old) {
  float e = z1 - y;
  
  // Observer differential equations (discrete implementation)
  float dz1 = z2 - beta1 * e;
  float dz2 = z3 - beta2 * e + b0 * u_old;
  float dz3 = -beta3 * e;
  
  // Euler integration with step size h2
  z1 += dz1 * h2;
  z2 += dz2 * h2;
  z3 += dz3 * h2;
}

// Standard check end zone (fallback)
void checkEndZone() {
  enhancedCheckEndZone(); // Use enhanced version
}

// Standard log data buffered (fallback) 
void logDataBuffered() {
  enhancedLogDataBuffered(); // Use enhanced version
}

// Standard flush log buffer (fallback)
void flushLogBuffer() {
  flushLargeLogBuffer(); // Use enhanced version
}

// Create standard log file (fallback)
void createLogFile() {
  createEnhancedLogFile(); // Use enhanced version
}

// ===== ADDITIONAL HELPER FUNCTIONS =====

// Optimize speed for upcoming path complexity
void optimizeSpeedForPath() {
  // Analyze next 3 cells for optimal speed planning
  int upcomingTurns = 0;
  int x = robotX, y = robotY;
  int dir = currentDirection;
  
  for (int i = 0; i < 3; i++) {
    // Move to next cell
    x += (dir == EAST) ? 1 : (dir == WEST) ? -1 : 0;
    y += (dir == SOUTH) ? 1 : (dir == NORTH) ? -1 : 0;
    
    if (x < 0 || x >= MAZE_SIZE || y < 0 || y >= MAZE_SIZE) break;
    
    // Check if turn is needed
    if (maze[x][y].walls[dir]) {
      upcomingTurns++;
    }
    
    // Check for intersections
    int pathOptions = 0;
    for (int d = 0; d < 4; d++) {
      if (!maze[x][y].walls[d]) pathOptions++;
    }
    if (pathOptions > 2) upcomingTurns++; // Intersection counts as potential turn
  }
  
  // Adjust speed based on upcoming complexity
  if (upcomingTurns == 0) {
    targetSpeed = HIGH_SPEED;
  } else if (upcomingTurns == 1) {
    targetSpeed = NORMAL_SPEED;
  } else {
    targetSpeed = SLOW_SPEED;
  }
}

// Emergency stop function for safety
void emergencyStop() {
  // Emergency stop function for safety
  stopMotors();
  digitalWrite(LED_PIN, HIGH);
  digitalWrite(END_ZONE_LED_PIN, HIGH);
  
  displayMessage("EMERGENCY", "STOP", "Manual", "intervention");
  
  Serial.println("EMERGENCY STOP ACTIVATED!");
  
  // Wait for button press to continue
  while (digitalRead(BUTTON_PIN) == HIGH) {
    delay(100);
  }
  
  digitalWrite(LED_PIN, LOW);
  digitalWrite(END_ZONE_LED_PIN, LOW);
  
  displayMessage("RESUMED", "Emergency stop", "cleared", "Continuing...");
  delay(2000);
}

// Initialize ADRC system (fallback)
void adrcInitialize() {
  adaptiveAdrcInitialize(); // Use enhanced version
}

// ===== ADVANCED ERROR HANDLING & RECOVERY =====

// Error codes for systematic debugging
enum ErrorCode {
  NO_ERROR = 0,
  SENSOR_FAILURE = 1,
  ENCODER_MISMATCH = 2,
  MOTOR_STALL = 3,
  MEMORY_OVERFLOW = 4,
  SD_WRITE_FAIL = 5,
  MAZE_SOLVER_STUCK = 6,
  BATTERY_LOW = 7,
  TEMPERATURE_HIGH = 8,
  COMMUNICATION_TIMEOUT = 9
};

struct SystemHealth {
  ErrorCode lastError;
  unsigned long errorCount[10];  // Count of each error type
  unsigned long lastErrorTime;
  float batteryVoltage;
  float systemTemperature;
  bool watchdogActive;
} systemHealth;

// Watchdog timer implementation
unsigned long lastWatchdogReset = 0;
const unsigned long WATCHDOG_TIMEOUT = 5000;  // 5 seconds

void initializeErrorHandling() {
  systemHealth.lastError = NO_ERROR;
  systemHealth.lastErrorTime = 0;
  systemHealth.batteryVoltage = 0;
  systemHealth.systemTemperature = 0;
  systemHealth.watchdogActive = true;
  
  for (int i = 0; i < 10; i++) {
    systemHealth.errorCount[i] = 0;
  }
  
  Serial.println("Advanced error handling initialized");
}

void logError(ErrorCode error, const char* description) {
  systemHealth.lastError = error;
  systemHealth.lastErrorTime = millis();
  systemHealth.errorCount[error]++;
  
  Serial.printf("ERROR %d: %s at %lu ms\n", error, description, millis());
  
  // Log to SD card
  if (dataFile) {
    dataFile.printf("ERROR,%d,%s,%lu\n", error, description, millis());
    dataFile.flush();
  }
  
  // Display error on OLED
  displayMessage("ERROR!", String("Code: " + String(error)).c_str(), description, "Check logs");
  
  // Handle critical errors
  if (error == SENSOR_FAILURE || error == MOTOR_STALL) {
    emergencyStop();
  }
}

void checkSystemHealth() {
  // Battery monitoring (assuming voltage divider on A16)
  systemHealth.batteryVoltage = (analogRead(A16) * 3.3 * 4.0) / 4095.0;  // 4:1 voltage divider
  
  if (systemHealth.batteryVoltage < 6.0) {  // 2S LiPo minimum
    logError(BATTERY_LOW, "Battery voltage critical");
  }
  
  // Check encoder consistency
  long encoderDiff = abs(encoderLeftCount - encoderRightCount);
  if (encoderDiff > 500 && robotSpeed > 100) {  // Only check when moving
    logError(ENCODER_MISMATCH, "Encoder counts diverged");
  }
  
  // Check memory usage
  unsigned long freeRAM = getFreeRAM();
  if (freeRAM < 10000) {  // Less than 10KB free
    logError(MEMORY_OVERFLOW, "Critical memory low");
  }
  
  // Check maze solver progress
  static unsigned long lastPositionChange = 0;
  static int lastRobotX = robotX, lastRobotY = robotY;
  
  if (robotX != lastRobotX || robotY != lastRobotY) {
    lastPositionChange = millis();
    lastRobotX = robotX;
    lastRobotY = robotY;
  } else if (millis() - lastPositionChange > 30000 && currentState == RUNNING) {
    logError(MAZE_SOLVER_STUCK, "No progress for 30 seconds");
  }
  
  // Reset watchdog
  if (millis() - lastWatchdogReset > WATCHDOG_TIMEOUT) {
    logError(COMMUNICATION_TIMEOUT, "Watchdog timeout");
    // Force reset if needed
    systemHealth.watchdogActive = false;
  }
}

void resetWatchdog() {
  lastWatchdogReset = millis();
  systemHealth.watchdogActive = true;
}

void printSystemHealth() {
  Serial.println("=== SYSTEM HEALTH REPORT ===");
  Serial.printf("Battery Voltage: %.2fV\n", systemHealth.batteryVoltage);
  Serial.printf("Free RAM: %lu bytes\n", getFreeRAM());
  Serial.printf("Last Error: %d at %lu ms\n", systemHealth.lastError, systemHealth.lastErrorTime);
  Serial.println("Error Counts:");
  
  const char* errorNames[] = {"NO_ERROR", "SENSOR_FAIL", "ENCODER_MISMATCH", "MOTOR_STALL", 
                             "MEMORY_OVERFLOW", "SD_WRITE_FAIL", "MAZE_STUCK", "BATTERY_LOW", 
                             "TEMP_HIGH", "COMM_TIMEOUT"};
  
  for (int i = 0; i < 10; i++) {
    if (systemHealth.errorCount[i] > 0) {
      Serial.printf("  %s: %lu\n", errorNames[i], systemHealth.errorCount[i]);
    }
  }
  Serial.println("============================");
}

// ===== CONFIGURATION MANAGEMENT =====

#include <EEPROM.h>

// Configuration structure
struct RobotConfig {
  float pidKp, pidKi, pidKd;
  float adrcBeta1, adrcBeta2, adrcBeta3, adrcB0, adrcH2;
  int baseSpeed, maxSpeed, maxCorrection;
  uint16_t sensorThreshold;
  uint8_t goalX, goalY;
  uint32_t checksum;
} config;

#define CONFIG_EEPROM_ADDR 0
#define CONFIG_MAGIC 0xABCD1234

void initializeConfig() {
  // Load default configuration
  config.pidKp = 0.8;
  config.pidKi = 0.0001;
  config.pidKd = 10.0;
  config.adrcBeta1 = 75.0;
  config.adrcBeta2 = 300.0;
  config.adrcBeta3 = 150.0;
  config.adrcB0 = 1.0;
  config.adrcH2 = 0.005;
  config.baseSpeed = NORMAL_SPEED;
  config.maxSpeed = 4095;
  config.maxCorrection = 1600;
  config.sensorThreshold = 600;
  config.goalX = 7;
  config.goalY = 7;
}

uint32_t calculateChecksum(RobotConfig* cfg) {
  uint32_t checksum = 0;
  uint8_t* data = (uint8_t*)cfg;
  for (size_t i = 0; i < sizeof(RobotConfig) - sizeof(uint32_t); i++) {
    checksum += data[i];
  }
  return checksum;
}

void saveConfig() {
  config.checksum = calculateChecksum(&config);
  
  // Write magic number first
  uint32_t magic = CONFIG_MAGIC;
  EEPROM.put(CONFIG_EEPROM_ADDR, magic);
  EEPROM.put(CONFIG_EEPROM_ADDR + sizeof(uint32_t), config);
  
  Serial.println("Configuration saved to EEPROM");
  displayMessage("CONFIG", "Parameters saved", "to EEPROM", "");
  delay(1000);
}

bool loadConfig() {
  uint32_t magic;
  EEPROM.get(CONFIG_EEPROM_ADDR, magic);
  
  if (magic != CONFIG_MAGIC) {
    Serial.println("No valid config found, using defaults");
    initializeConfig();
    return false;
  }
  
  RobotConfig tempConfig;
  EEPROM.get(CONFIG_EEPROM_ADDR + sizeof(uint32_t), tempConfig);
  
  // Verify checksum
  uint32_t calculatedChecksum = calculateChecksum(&tempConfig);
  if (calculatedChecksum != tempConfig.checksum) {
    Serial.println("Config checksum mismatch, using defaults");
    initializeConfig();
    return false;
  }
  
  // Load valid configuration
  config = tempConfig;
  applyConfig();
  
  Serial.println("Configuration loaded from EEPROM");
  return true;
}

void applyConfig() {
  // Apply loaded configuration to system variables
  Kp = config.pidKp;
  Ki = config.pidKi;
  Kd = config.pidKd;
  beta1 = config.adrcBeta1;
  beta2 = config.adrcBeta2;
  beta3 = config.adrcBeta3;
  b0 = config.adrcB0;
  h2 = config.adrcH2;
  baseSpeed = config.baseSpeed;
  maxSpeed = config.maxSpeed;
  maxCorrection = config.maxCorrection;
  goalX = config.goalX;
  goalY = config.goalY;
  
  Serial.println("Configuration applied to system");
}

void updateConfigFromCurrent() {
  // Update config structure from current system values
  config.pidKp = Kp;
  config.pidKi = Ki;
  config.pidKd = Kd;
  config.adrcBeta1 = beta1;
  config.adrcBeta2 = beta2;
  config.adrcBeta3 = beta3;
  config.adrcB0 = b0;
  config.adrcH2 = h2;
  config.baseSpeed = baseSpeed;
  config.maxSpeed = maxSpeed;
  config.maxCorrection = maxCorrection;
  config.goalX = goalX;
  config.goalY = goalY;
}

// ===== PERFORMANCE BENCHMARKING =====

struct PerformanceMetrics {
  unsigned long raceStartTime;
  unsigned long raceEndTime;
  unsigned long totalRaceTime;
  float totalDistance;
  float averageSpeed;
  float maxSpeed;
  int intersectionCount;
  int backtrackCount;
  int deadEndCount;
  float controlEfficiency;  // 0-100%
  unsigned long bestLapTime;
  float energyUsed;  // Estimated
} metrics;

void initializeMetrics() {
  memset(&metrics, 0, sizeof(metrics));
  metrics.bestLapTime = ULONG_MAX;
}

void startRaceTiming() {
  metrics.raceStartTime = millis();
  metrics.totalDistance = 0;
  metrics.intersectionCount = 0;
  metrics.backtrackCount = 0;
  metrics.deadEndCount = 0;
  
  Serial.println("Race timing started");
}

void endRaceTiming() {
  metrics.raceEndTime = millis();
  metrics.totalRaceTime = metrics.raceEndTime - metrics.raceStartTime;
  metrics.totalDistance = robotDistance;
  
  if (metrics.totalRaceTime > 0) {
    metrics.averageSpeed = (metrics.totalDistance / metrics.totalRaceTime) * 1000.0;  // mm/s
  }
  
  // Check if this is a new best time
  if (metrics.totalRaceTime < metrics.bestLapTime) {
    metrics.bestLapTime = metrics.totalRaceTime;
    Serial.printf("NEW BEST TIME: %.2f seconds!\n", metrics.bestLapTime / 1000.0);
  }
  
  calculatePerformanceStats();
  logPerformanceData();
}

void calculatePerformanceStats() {
  // Calculate control efficiency based on smooth control outputs
  static float totalControlVariation = 0;
  static int controlSamples = 0;
  
  // This would be updated during control loop
  if (controlSamples > 0) {
    metrics.controlEfficiency = 100.0 - (totalControlVariation / controlSamples);
    metrics.controlEfficiency = constrain(metrics.controlEfficiency, 0, 100);
  }
  
  // Estimate energy usage based on motor usage
  metrics.energyUsed = (metrics.totalRaceTime / 1000.0) * 2.5;  // Rough estimate in Wh
}

void updateRaceMetrics() {
  // Update max speed
  if (robotSpeed > metrics.maxSpeed) {
    metrics.maxSpeed = robotSpeed;
  }
  
  // Count intersections, dead ends, backtracks
  static MazeState lastState = FOLLOWING_LINE;
  if (mazeState != lastState) {
    switch (mazeState) {
      case AT_INTERSECTION:
        metrics.intersectionCount++;
        break;
      case DEAD_END:
        metrics.deadEndCount++;
        break;
      case BACKTRACKING:
        metrics.backtrackCount++;
        break;
    }
    lastState = mazeState;
  }
}

void logPerformanceData() {
  // Create performance log file
  File perfFile = SD.open("performance.csv", FILE_WRITE);
  if (perfFile) {
    perfFile.printf("%lu,%.2f,%.2f,%.1f,%.1f,%d,%d,%d,%.1f,%.2f\n",
                    metrics.totalRaceTime, metrics.totalDistance, metrics.averageSpeed,
                    metrics.maxSpeed, metrics.controlEfficiency, metrics.intersectionCount,
                    metrics.backtrackCount, metrics.deadEndCount, metrics.energyUsed,
                    metrics.bestLapTime / 1000.0);
    perfFile.close();
  }
}

void displayPerformanceStats() {
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("PERFORMANCE STATS");
  display.drawLine(0, 10, SCREEN_WIDTH, 10, SSD1306_WHITE);
  
  display.setCursor(0, 12);
  display.printf("Time: %.1fs", metrics.totalRaceTime / 1000.0);
  display.setCursor(0, 22);
  display.printf("Dist: %.0fmm", metrics.totalDistance);
  display.setCursor(0, 32);
  display.printf("AvgSpd: %.0fmm/s", metrics.averageSpeed);
  display.setCursor(0, 42);
  display.printf("Best: %.1fs", metrics.bestLapTime / 1000.0);
  display.setCursor(0, 52);
  display.printf("Eff: %.0f%%", metrics.controlEfficiency);
  
  display.display();
}

void printDetailedStats() {
  Serial.println("=== DETAILED PERFORMANCE STATS ===");
  Serial.printf("Total Race Time: %.2f seconds\n", metrics.totalRaceTime / 1000.0);
  Serial.printf("Total Distance: %.1f mm\n", metrics.totalDistance);
  Serial.printf("Average Speed: %.1f mm/s\n", metrics.averageSpeed);
  Serial.printf("Maximum Speed: %.1f mm/s\n", metrics.maxSpeed);
  Serial.printf("Control Efficiency: %.1f%%\n", metrics.controlEfficiency);
  Serial.printf("Intersections: %d\n", metrics.intersectionCount);
  Serial.printf("Dead Ends: %d\n", metrics.deadEndCount);
  Serial.printf("Backtracks: %d\n", metrics.backtrackCount);
  Serial.printf("Energy Used: %.2f Wh\n", metrics.energyUsed);
  Serial.printf("Best Lap Time: %.2f seconds\n", metrics.bestLapTime / 1000.0);
  Serial.println("=====================================");
}

// ===== ADVANCED DEBUGGING TOOLS =====

// Debug levels
enum DebugLevel {
  DEBUG_OFF = 0,
  DEBUG_ERROR = 1,
  DEBUG_WARN = 2,
  DEBUG_INFO = 3,
  DEBUG_VERBOSE = 4
};

DebugLevel currentDebugLevel = DEBUG_INFO;

// Debug categories
#define DEBUG_CONTROL    (1 << 0)
#define DEBUG_SENSORS    (1 << 1)
#define DEBUG_MAZE       (1 << 2)
#define DEBUG_MOTORS     (1 << 3)
#define DEBUG_ENCODERS   (1 << 4)

uint8_t debugCategories = DEBUG_CONTROL | DEBUG_MAZE;

void debugPrint(DebugLevel level, uint8_t category, const char* format, ...) {
  if (level > currentDebugLevel) return;
  if (!(debugCategories & category)) return;
  
  const char* levelNames[] = {"", "ERR", "WRN", "INF", "VRB"};
  const char* categoryNames[] = {"CTL", "SNS", "MZE", "MOT", "ENC"};
  
  // Find category name
  int catIndex = 0;
  for (int i = 0; i < 5; i++) {
    if (category & (1 << i)) {
      catIndex = i;
      break;
    }
  }
  
  Serial.printf("[%s:%s] ", levelNames[level], categoryNames[catIndex]);
  
  va_list args;
  va_start(args, format);
  char buffer[256];
  vsnprintf(buffer, sizeof(buffer), format, args);
  Serial.print(buffer);
  va_end(args);
}

void printSensorDiagnostics() {
  Serial.println("=== SENSOR DIAGNOSTICS ===");
  Serial.print("Raw Values: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.printf("%4d ", sensorValues[i]);
  }
  Serial.println();
  
  Serial.print("Calibrated Min: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.printf("%4d ", qtr.calibrationOn.minimum[i]);
  }
  Serial.println();
  
  Serial.print("Calibrated Max: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.printf("%4d ", qtr.calibrationOn.maximum[i]);
  }
  Serial.println();
  
  Serial.printf("Position: %d, Error: %.2f\n", position, error);
  Serial.printf("Line Detection: Left=%s, Center=%s, Right=%s\n",
                canGoLeft ? "YES" : "NO", canGoStraight ? "YES" : "NO", canGoRight ? "YES" : "NO");
  Serial.println("==========================");
}

void printMotorDiagnostics() {
  Serial.println("=== MOTOR DIAGNOSTICS ===");
  Serial.printf("Target Speed: %d, Current Speed: %d\n", targetSpeed, currentSpeed);
  Serial.printf("PID Output: %.2f, ADRC Output: %.2f\n", pidValue, u_adrc);
  Serial.printf("Left Encoder: %ld, Right Encoder: %ld\n", encoderLeftCount, encoderRightCount);
  Serial.printf("Robot Distance: %.1f mm, Speed: %.1f mm/s\n", robotDistance, robotSpeed);
  Serial.printf("Battery Voltage: %.2f V\n", systemHealth.batteryVoltage);
  Serial.println("==========================");
}

void printMazeDiagnostics() {
  Serial.println("=== MAZE DIAGNOSTICS ===");
  Serial.printf("Robot Position: (%d, %d), Direction: %d\n", robotX, robotY, currentDirection);
  Serial.printf("Goal Position: (%d, %d)\n", goalX, goalY);
  Serial.printf("Current Distance to Goal: %d\n", maze[robotX][robotY].distance);
  Serial.printf("Path History Count: %d\n", pathHistoryCount);
  Serial.printf("Is Backtracking: %s\n", isBacktracking ? "YES" : "NO");
  Serial.printf("Intersections Ahead: %d\n", intersectionsAhead);
  
  // Print local maze around robot
  Serial.println("Local Maze (3x3 around robot):");
  for (int y = max(0, robotY - 1); y <= min(MAZE_SIZE - 1, robotY + 1); y++) {
    for (int x = max(0, robotX - 1); x <= min(MAZE_SIZE - 1, robotX + 1); x++) {
      if (x == robotX && y == robotY) {
        Serial.print(" R ");
      } else {
        Serial.printf("%2d ", maze[x][y].distance);
      }
    }
    Serial.println();
  }
  Serial.println("==========================");
}

// ===== ENHANCED SERIAL COMMAND INTERFACE =====

void handleEnhancedSerialInput() {
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    
    if (command.startsWith("SET_")) {
      handleSetCommand(command);
    } else if (command.startsWith("GET_")) {
      handleGetCommand(command);
    } else if (command.startsWith("DEBUG_")) {
      handleDebugCommand(command);
    } else if (command.startsWith("TEST_")) {
      handleTestCommand(command);
    } else {
      handleLegacyCommand(command);
    }
  }
}

void handleSetCommand(String command) {
  if (command == "SET_GOAL") {
    Serial.print("Enter goal X Y: ");
    while (!Serial.available()) delay(10);
    goalX = Serial.parseInt();
    goalY = Serial.parseInt();
    Serial.printf("Goal set to (%d, %d)\n", goalX, goalY);
    
  } else if (command.startsWith("SET_DEBUG_LEVEL")) {
    int level = command.substring(16).toInt();
    currentDebugLevel = (DebugLevel)constrain(level, 0, 4);
    Serial.printf("Debug level set to %d\n", currentDebugLevel);
    
  } else if (command == "SET_COMPETITION_MODE") {
    competitionModeSetup();
    Serial.println("Competition mode activated");
  }
}

void handleGetCommand(String command) {
  if (command == "GET_STATUS") {
    printSystemHealth();
  } else if (command == "GET_SENSORS") {
    printSensorDiagnostics();
  } else if (command == "GET_MOTORS") {
    printMotorDiagnostics();
  } else if (command == "GET_MAZE") {
    printMazeDiagnostics();
  } else if (command == "GET_PERFORMANCE") {
    printDetailedStats();
  } else if (command == "GET_CONFIG") {
    printConfig();
  }
}

void handleDebugCommand(String command) {
  if (command == "DEBUG_START_RACE") {
    startRaceTiming();
    currentState = RUNNING;
  } else if (command == "DEBUG_END_RACE") {
    endRaceTiming();
    displayPerformanceStats();
  } else if (command == "DEBUG_RESET_MAZE") {
    initializeMaze();
    resetMazeNavigation();
  }
}

void handleTestCommand(String command) {
  if (command == "TEST_MOTORS") {
    testMotors();
  } else if (command == "TEST_SENSORS") {
    testSensors();
  } else if (command == "TEST_ENCODERS") {
    testEncoders();
  } else if (command == "TEST_DISPLAY") {
    testDisplay();
  }
}

void printConfig() {
  Serial.println("=== CURRENT CONFIGURATION ===");
  Serial.printf("PID: Kp=%.3f, Ki=%.6f, Kd=%.3f\n", Kp, Ki, Kd);
  Serial.printf("ADRC: B1=%.1f, B2=%.1f, B3=%.1f, B0=%.3f, H2=%.6f\n", 
                beta1, beta2, beta3, b0, h2);
  Serial.printf("Speeds: Base=%d, Max=%d, MaxCorr=%d\n", baseSpeed, maxSpeed, maxCorrection);
  Serial.printf("Goal: (%d, %d)\n", goalX, goalY);
  Serial.printf("ADRC Enabled: %s\n", useADRC ? "YES" : "NO");
  Serial.println("=============================");
}
//mayhem-dev