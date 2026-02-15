/*
 *  Ultimate Locomotive Speed Matcher with C/MRI for JMRI
 *  Version 7 - Best of all features combined
 *  
 *  Features:
 *  - Optimized 8-inch spacing for speed matching precision
 *  - Averaging of multiple runs (configurable samples)
 *  - Full C/MRI integration with JMRI
 *  - Edge detection for reliable IR sensor triggering
 *  - Real-time speed display to JMRI
 *  - Sensor state reporting
 *  - High precision (0.01 MPH resolution)
 *  - 90-second timeout for very slow speeds
 */
 
 //========== Customization ==================================
#define O    48
#define S    64
#define HO   87.1
#define OO   96
#define TT   120
#define N_UK 148
#define N_US 160
#define Z    220
float scale = HO;             // change HO to your scale

#define MPH 1.0
#define KPH 1.609344
float speedUnits = MPH;       // select MPH or KPH

#define INCHES  1
#define CM      2
float distance = 8.0;          // 8 inches optimal for speed matching
int distUnits = INCHES;        // select INCHES or CM

#define TIMEOUT_MS 90000       // 90 second timeout for very slow speeds

// C/MRI Configuration
#define CMRI_ENABLED true      // Set to false to disable C/MRI
#define CMRI_ADDRESS 0         // Node address (0-127), must match JMRI
#define BAUD_RATE 9600         // C/MRI standard is 9600 with 8N2

// Speed Matching Features
#define AVERAGING_ENABLED true // Average multiple runs
#define NUM_SAMPLES 3          // Number of runs to average (1-10)
#define REVIEW_DELAY 3000      // milliseconds to display result before ready

//=========== End Customization ===============================

#define ST_READY      1
#define ST_DETECT_LB  2
#define ST_DETECT_RB  3
#define ST_CALC       4
#define ST_WAITING    5

int state;
const unsigned leftLED = A0;
const unsigned rghtLED = A1;
unsigned long timerStart;
unsigned long elapsedTime;
float constant;
float lastSpeed = 0.0;
float lastAvgSpeed = 0.0;

// Sensor state tracking
bool leftTriggered = false;
bool rightTriggered = false;
bool leftWasDetected = false;
bool rightWasDetected = false;

// Speed matching features
float speedReadings[NUM_SAMPLES];
int readingIndex = 0;
int numReadings = 0;

// I2C LCD setup
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <CMRI.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);  // Change to 0x3F if needed

// C/MRI setup
// Node address, 24 inputs, 48 outputs (SMINI configuration)
CMRI cmri(CMRI_ADDRESS, 24, 48);

// CMRI Bit Assignments:
// INPUTS (to JMRI):
//   Bit 0: Left IR Sensor
//   Bit 1: Right IR Sensor
//   Bit 2: Measurement in progress
//   Bit 3: Timeout occurred
// OUTPUTS (from JMRI to Arduino):
//   Bits 0-15: Current speed value (speed * 100, allows 0-655.35 MPH)
//   Bits 16-31: Average speed value (avgSpeed * 100)

void setup() {
  // Initialize serial for C/MRI (8N2 format required)
  Serial.begin(BAUD_RATE, SERIAL_8N2);
  
  lcd.init();
  lcd.backlight();
  lcd.clear();
  
  pinMode(rghtLED, INPUT);
  pinMode(leftLED, INPUT);
  state = ST_READY;
  
  // Display startup info
  lcd.setCursor(0, 0);
  lcd.print("Speed Matcher");
  lcd.setCursor(0, 1);
  if (CMRI_ENABLED) {
    lcd.print("CMRI Node: ");
    lcd.print(CMRI_ADDRESS);
  } else {
    lcd.print("CMRI: Disabled");
  }
  delay(2000);
  
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Dist: ");
  lcd.print(distance, 1);
  lcd.print(" in");
  lcd.setCursor(0, 1);
  lcd.print("Scale: ");
  if (scale == HO) lcd.print("HO");
  else if (scale == N_US) lcd.print("N");
  else if (scale == O) lcd.print("O");
  else if (scale == S) lcd.print("S");
  else lcd.print(scale, 1);
  delay(2000);
  
  display("Ready...");
  
  // Calculate constant for speed calculation
  if (distUnits == CM) distance = distance / 2.54;
  constant = distance * scale / 12. / 5280. * speedUnits;
  
  // Initialize averaging array
  for (int i = 0; i < NUM_SAMPLES; i++) {
    speedReadings[i] = 0.0;
  }
}

void loop() {
  // CRITICAL: Process C/MRI communication
  if (CMRI_ENABLED) {
    cmri.process();
  }
  
  // Read current sensor states
  bool leftNow = detected(leftLED);
  bool rightNow = detected(rghtLED);
  
  // Update C/MRI inputs (visible to JMRI as sensors)
  if (CMRI_ENABLED) {
    cmri.set_bit(0, leftNow);   // CS1 - Left sensor
    cmri.set_bit(1, rightNow);  // CS2 - Right sensor
    cmri.set_bit(2, (state != ST_READY && state != ST_WAITING)); // Measuring
    cmri.set_bit(3, false);     // Timeout flag (cleared each loop)
  }
  
  // Detect rising edge (transition from inactive to active)
  bool leftRisingEdge = leftNow && !leftWasDetected;
  bool rightRisingEdge = rightNow && !rightWasDetected;
  
  // Update previous states
  leftWasDetected = leftNow;
  rightWasDetected = rightNow;
  
  int newState = state;
  
  switch (state) {
    case ST_READY:
      // Reset trigger flags
      leftTriggered = false;
      rightTriggered = false;
      
      // Detect rising edge on either sensor
      if (leftRisingEdge) {
        timerStart = millis();
        leftTriggered = true;
        newState = ST_DETECT_RB;
        display("L->R detecting");
      }
      else if (rightRisingEdge) {
        timerStart = millis();
        rightTriggered = true;
        newState = ST_DETECT_LB;
        display("R->L detecting");
      }
      break;
      
    case ST_DETECT_LB:
      // Waiting for LEFT sensor rising edge (right was first)
      if (leftRisingEdge && !leftTriggered) {
        elapsedTime = millis() - timerStart;
        leftTriggered = true;
        newState = ST_CALC;
      }
      else {
        // Show elapsed time while waiting
        unsigned long elapsed = millis() - timerStart;
        lcd.setCursor(0, 1);
        lcd.print("Wait: ");
        lcd.print(elapsed / 1000.0, 1);
        lcd.print("s   ");
      }
      
      // Timeout check
      if (millis() - timerStart > TIMEOUT_MS) {
        newState = ST_READY;
        if (CMRI_ENABLED) {
          cmri.set_bit(3, true);  // Set timeout flag
        }
        display("Timeout!");
        delay(1500);
        display("Ready...");
      }
      break;
      
    case ST_DETECT_RB:
      // Waiting for RIGHT sensor rising edge (left was first)
      if (rightRisingEdge && !rightTriggered) {
        elapsedTime = millis() - timerStart;
        rightTriggered = true;
        newState = ST_CALC;
      }
      else {
        // Show elapsed time while waiting
        unsigned long elapsed = millis() - timerStart;
        lcd.setCursor(0, 1);
        lcd.print("Wait: ");
        lcd.print(elapsed / 1000.0, 1);
        lcd.print("s   ");
      }
      
      // Timeout check
      if (millis() - timerStart > TIMEOUT_MS) {
        newState = ST_READY;
        if (CMRI_ENABLED) {
          cmri.set_bit(3, true);  // Set timeout flag
        }
        display("Timeout!");
        delay(1500);
        display("Ready...");
      }
      break;
      
    case ST_CALC:
      {
        // Calculate speed
        float speed = constant / (elapsedTime / 1000. / 3600.);
        lastSpeed = speed;
        
        // Store reading for averaging
        if (AVERAGING_ENABLED && NUM_SAMPLES > 1) {
          speedReadings[readingIndex] = speed;
          readingIndex = (readingIndex + 1) % NUM_SAMPLES;
          if (numReadings < NUM_SAMPLES) numReadings++;
          
          // Calculate average
          float avgSpeed = 0.0;
          for (int i = 0; i < numReadings; i++) {
            avgSpeed += speedReadings[i];
          }
          avgSpeed /= numReadings;
          lastAvgSpeed = avgSpeed;
          
          displaySpeedWithAverage(speed, avgSpeed, speedUnits);
          
          // Send to JMRI via C/MRI outputs
          if (CMRI_ENABLED) {
            sendSpeedToCMRI(speed, avgSpeed);
          }
        } else {
          // No averaging
          lastAvgSpeed = speed;
          display(speed, speedUnits);
          
          if (CMRI_ENABLED) {
            sendSpeedToCMRI(speed, speed);
          }
        }
        
        newState = ST_WAITING;
        timerStart = millis();
        break;
      }
    
    case ST_WAITING:
      // Review delay - show results before clearing
      if (millis() - timerStart < REVIEW_DELAY) break;
      
      // Wait for both sensors to be clear
      if (!leftNow && !rightNow) {
        newState = ST_READY;
        display("Ready...");
      }
      break;
  }
  
  state = newState;
}

boolean detected(unsigned pin) {
  return (analogRead(pin) < 500);
}

void display(const char* text) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print(text);
}

void display(float speed, float units) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Speed: ");
  lcd.print(speed, 2);  // 2 decimal places
  if (units == MPH)
    lcd.print(" SMPH");
  else
    lcd.print(" SKPH");
  
  lcd.setCursor(0, 1);
  lcd.print("Time: ");
  lcd.print(elapsedTime / 1000.0, 2);
  lcd.print("s");
}

void displaySpeedWithAverage(float currentSpeed, float avgSpeed, float units) {
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Now:");
  lcd.print(currentSpeed, 2);
  if (units == MPH)
    lcd.print(" SMPH");
  else
    lcd.print(" SKPH");
  
  lcd.setCursor(0, 1);
  lcd.print("Avg:");
  lcd.print(avgSpeed, 2);
  lcd.print(" (");
  lcd.print(numReadings);
  lcd.print(")");
}

void sendSpeedToCMRI(float currentSpeed, float avgSpeed) {
  // Convert speeds to integers (multiply by 100 for 0.01 resolution)
  // This allows range of 0-655.35 MPH (should be plenty!)
  unsigned int speedInt = (unsigned int)(currentSpeed * 100);
  unsigned int avgSpeedInt = (unsigned int)(avgSpeed * 100);
  
  // Send current speed to output bits 0-15 (16 bits)
  for (int i = 0; i < 16; i++) {
    cmri.set_bit(i, bitRead(speedInt, i));
  }
  
  // Send average speed to output bits 16-31 (16 bits)
  for (int i = 0; i < 16; i++) {
    cmri.set_bit(16 + i, bitRead(avgSpeedInt, i));
  }
  
  // Additional status bits (optional)
  // Bit 32: Averaging enabled
  cmri.set_bit(32, AVERAGING_ENABLED);
  
  // Bit 33: Has multiple samples
  cmri.set_bit(33, (numReadings > 1));
}
