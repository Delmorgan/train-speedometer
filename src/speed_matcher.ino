/*
 *  Ultimate Locomotive Speed Matcher with NCE Cab Bus AIU for JMRI
 *  Version 8 - NCE Cab Bus integration
 *
 *  Features:
 *  - Optimized 8-inch spacing for speed matching precision
 *  - Averaging of multiple runs (configurable samples)
 *  - NCE Cab Bus AIU integration with JMRI
 *  - Edge detection for reliable IR sensor triggering
 *  - Real-time speed reporting via 14-bit AIU inputs
 *  - High precision (0.01 MPH resolution)
 *  - 90-second timeout for very slow speeds
 *
 *  Hardware:
 *  - RS485 transceiver (MAX485 or SN75176) between Arduino and NCE cab bus
 *  - TX enable pin connected to DE/RE on the RS485 transceiver
 *  - NCE cab bus uses RJ12 connectors
 *  - IR sensors on A0 (left) and A1 (right)
 *  - 16x2 I2C LCD at address 0x27
 *
 *  AIU Bit Layout (14 bits, JMRI sensors NS49-NS62 at address 4):
 *  - Bits 0-12: Speed x 100 (13 bits, 0-8191 = 0.00-81.91 MPH)
 *  - Bit 13:    New reading toggle (flips on each new measurement)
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

// NCE Cab Bus Configuration
#define NCE_ENABLED true       // Set to false to disable NCE cab bus
#define CAB_BUS_ADDRESS 4      // AIU address (1-63), must match JMRI
#define RS485_TX_ENABLE_PIN 4  // Pin connected to DE/RE on RS485 transceiver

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
#include <NceCabBus.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);  // Change to 0x3F if needed

// NCE Cab Bus setup
NceCabBus cabBus;
bool newReadingToggle = false;

// RS485 send callback
void sendRS485Bytes(uint8_t *bytes, uint8_t count) {
  digitalWrite(RS485_TX_ENABLE_PIN, HIGH);
  Serial.write(bytes, count);
  Serial.flush();
  digitalWrite(RS485_TX_ENABLE_PIN, LOW);
}

void setup() {
  // Initialize RS485 TX enable pin
  pinMode(RS485_TX_ENABLE_PIN, OUTPUT);
  digitalWrite(RS485_TX_ENABLE_PIN, LOW);

  // Initialize serial for NCE cab bus (9600 baud, 8N2 format)
  Serial.begin(9600, SERIAL_8N2);

  // Configure NCE cab bus
  if (NCE_ENABLED) {
    cabBus.setCabAddress(CAB_BUS_ADDRESS);
    cabBus.setCabType(AIU);
    cabBus.setRS485SendBytesHandler(sendRS485Bytes);
  }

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
  if (NCE_ENABLED) {
    lcd.print("NCE AIU Addr: ");
    lcd.print(CAB_BUS_ADDRESS);
  } else {
    lcd.print("NCE: Disabled");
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
  // Process NCE cab bus communication
  if (NCE_ENABLED) {
    while (Serial.available()) {
      cabBus.processByte(Serial.read());
    }
  }

  // Read current sensor states
  bool leftNow = detected(leftLED);
  bool rightNow = detected(rghtLED);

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

          // Send current speed to JMRI via NCE cab bus
          if (NCE_ENABLED) {
            sendSpeedToNCE(speed);
          }
        } else {
          // No averaging
          lastAvgSpeed = speed;
          display(speed, speedUnits);

          if (NCE_ENABLED) {
            sendSpeedToNCE(speed);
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

void sendSpeedToNCE(float currentSpeed) {
  // Convert speed to integer (multiply by 100 for 0.01 resolution)
  // 13 bits allows 0-8191, representing 0.00-81.91 MPH
  unsigned int speedInt = (unsigned int)(currentSpeed * 100);
  if (speedInt > 8191) speedInt = 8191;  // Clamp to 13-bit max

  // Toggle the new reading flag
  newReadingToggle = !newReadingToggle;

  // Pack into 14-bit AIU input word: bits 0-12 = speed, bit 13 = toggle
  unsigned int aiuBits = speedInt | ((unsigned int)newReadingToggle << 13);

  // Set AIU input bits (14 bits available)
  for (int i = 0; i < 14; i++) {
    cabBus.setAuiIoBitState(i, bitRead(aiuBits, i));
  }
}
