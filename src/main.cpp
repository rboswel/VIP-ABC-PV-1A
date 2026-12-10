#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_AS7343.h>
#include <stdint.h>
#include <stdbool.h>

// --- STEPPER & L298N HARDWARE PINS ---
#define IN1_PIN             26
#define IN2_PIN             25
#define IN3_PIN             27
#define IN4_PIN             33

// Optional: if you remove the ENA and ENB jumpers and wire them to PWM-capable GPIOs,
// set USE_PWM_ENABLE to true to limit average coil power (~55% duty cycle).
// Keep false when using the standard ENA/ENB jumpers on the L298N.
#define USE_PWM_ENABLE      false
#define ENA_PIN             14
#define ENB_PIN             32
#define ENABLE_DUTY         140   // ~55% of 255 (only used when USE_PWM_ENABLE is true)

#define DIR_CW              1
#define DIR_CCW             (-1)

#define STEPS_PER_REV       200
#define SEARCH_STEP_SIZE    200   // Steps per search increment
#define STEP_DELAY_MS       15    // Working step delay for reduced stall/resonance heat
#define SETTLE_DELAY_MS     50    // Delay after moving before re-sampling PAR

// --- I2C, MULTIPLEXER & AS7343 CONSTANTS ---
#define I2C_SDA_PIN         22
#define I2C_SCL_PIN         14
#define TCA_ADDR            0x70
#define AS7343_I2C_ADDR     0x39
#define NUM_LIGHT_SENSORS   4
#define AS7343_CHANNEL_COUNT 18

#define CHANNEL_PAR0        0
#define UNDER_PANEL_FIRST_CH 1
#define UNDER_PANEL_LAST_CH  3
#define UNDER_PANEL_COUNT   3

// --- PAR CONTROL THRESHOLDS (PERCENT OF SMOOTHED PAR0) ---
#define LOWER_CUTOFF_PCT    60
#define TARGET_RATIO_PCT    70
#define UPPER_CUTOFF_PCT    80

// --- FILTER & LOOP TIMING ---
#define EMA_ALPHA           0.2f
#define CHECK_INTERVAL_MS   1000
#define TCA_SETTLE_MS       5

Adafruit_AS7343 as7343;

float smoothedPAR0 = 0.0f;
bool baselineInitialized = false;

// 4-step full-step sequence
const uint8_t stepSeq[4][4] = {
  {HIGH, LOW,  HIGH, LOW},
  {LOW,  HIGH, HIGH, LOW},
  {LOW,  HIGH, LOW,  HIGH},
  {HIGH, LOW,  LOW,  HIGH}
};

// Function prototypes
void releaseCoils(void);
void stepMotor(int dir, int steps);
void tcaSelect(uint8_t channel);
void readLightChannels(uint16_t *readings);
uint32_t isolatePAR(const uint16_t *readings);
uint32_t readSensorOnChannel(uint8_t channel);
uint32_t getOpenSkyPAR(void);
uint32_t getUnderPanelPAR(void);
void moveTowardLowerPAR(uint32_t initialLight, uint32_t targetLight);
void moveTowardUpperPAR(uint32_t initialLight, uint32_t targetLight);

void releaseCoils(void) {
  digitalWrite(IN1_PIN, LOW);
  digitalWrite(IN2_PIN, LOW);
  digitalWrite(IN3_PIN, LOW);
  digitalWrite(IN4_PIN, LOW);
}

void stepMotor(int dir, int steps) {
  static int stepPhase = 0;

  for (int s = 0; s < steps; s++) {
    if (dir >= 0) {
      stepPhase = (stepPhase + 1) % 4;
    } else {
      stepPhase = (stepPhase - 1 + 4) % 4;
    }

    digitalWrite(IN1_PIN, stepSeq[stepPhase][0]);
    digitalWrite(IN2_PIN, stepSeq[stepPhase][1]);
    digitalWrite(IN3_PIN, stepSeq[stepPhase][2]);
    digitalWrite(IN4_PIN, stepSeq[stepPhase][3]);
    delay(STEP_DELAY_MS);
  }

  // De-energize coils after moving to reduce L298N and motor heating
  releaseCoils();
}

void tcaSelect(uint8_t channel) {
  if (channel > 7) {
    return;
  }
  Wire1.beginTransmission(TCA_ADDR);
  Wire1.write((uint8_t)(1U << channel));
  Wire1.endTransmission();
  delay(TCA_SETTLE_MS);
}

void readLightChannels(uint16_t *readings) {
  if (!as7343.readAllChannels(readings)) {
    for (int i = 0; i < AS7343_CHANNEL_COUNT; i++) {
      readings[i] = 0;
    }
  }
}

uint32_t isolatePAR(const uint16_t *readings) {
  uint32_t parSum = 0;
  parSum += readings[AS7343_CHANNEL_F1];
  parSum += readings[AS7343_CHANNEL_F2];
  parSum += readings[AS7343_CHANNEL_FZ];
  parSum += readings[AS7343_CHANNEL_F3];
  parSum += readings[AS7343_CHANNEL_F4];
  parSum += readings[AS7343_CHANNEL_F5];
  parSum += readings[AS7343_CHANNEL_FY];
  parSum += readings[AS7343_CHANNEL_FXL];
  parSum += readings[AS7343_CHANNEL_F6];
  parSum += readings[AS7343_CHANNEL_F7];
  parSum += readings[AS7343_CHANNEL_F8];
  return parSum;
}

uint32_t readSensorOnChannel(uint8_t channel) {
  tcaSelect(channel);
  uint16_t readings[AS7343_CHANNEL_COUNT];
  readLightChannels(readings);
  return isolatePAR(readings);
}

uint32_t getOpenSkyPAR(void) {
  return readSensorOnChannel(CHANNEL_PAR0);
}

uint32_t getUnderPanelPAR(void) {
  uint32_t totalPAR = 0;
  for (uint8_t ch = UNDER_PANEL_FIRST_CH; ch <= UNDER_PANEL_LAST_CH; ch++) {
    totalPAR += readSensorOnChannel(ch);
  }
  return totalPAR / UNDER_PANEL_COUNT;
}

// When under-panel PAR < 60% PAR0: try one direction; if it improves light,
// continue in that direction until reaching 70% PAR0. Otherwise try the other way.
void moveTowardLowerPAR(uint32_t initialLight, uint32_t targetLight) {
  int primaryDir = DIR_CW;
  int secondaryDir = DIR_CCW;

  stepMotor(primaryDir, SEARCH_STEP_SIZE);
  delay(SETTLE_DELAY_MS);
  uint32_t primaryLight = getUnderPanelPAR();

  if (primaryLight > initialLight) {
    uint32_t currentLight = primaryLight;
    while (currentLight < targetLight) {
      uint32_t prevLight = currentLight;
      stepMotor(primaryDir, SEARCH_STEP_SIZE);
      delay(SETTLE_DELAY_MS);
      currentLight = getUnderPanelPAR();
      if (currentLight <= prevLight) {
        break;
      }
    }
    return;
  }

  // Primary direction did not improve light: return to start and try opposite direction
  stepMotor(secondaryDir, SEARCH_STEP_SIZE);
  delay(SETTLE_DELAY_MS);

  stepMotor(secondaryDir, SEARCH_STEP_SIZE);
  delay(SETTLE_DELAY_MS);
  uint32_t secondaryLight = getUnderPanelPAR();

  if (secondaryLight > initialLight) {
    uint32_t currentLight = secondaryLight;
    while (currentLight < targetLight) {
      uint32_t prevLight = currentLight;
      stepMotor(secondaryDir, SEARCH_STEP_SIZE);
      delay(SETTLE_DELAY_MS);
      currentLight = getUnderPanelPAR();
      if (currentLight <= prevLight) {
        break;
      }
    }
    return;
  }

  // Neither direction improved light: return to starting position
  stepMotor(primaryDir, SEARCH_STEP_SIZE);
  delay(SETTLE_DELAY_MS);
}

// When under-panel PAR > 80% PAR0: probe one direction; if it reduces light,
// continue until reaching 70% PAR0. Otherwise return to start and try the other way.
void moveTowardUpperPAR(uint32_t initialLight, uint32_t targetLight) {
  int primaryDir = DIR_CCW;
  int secondaryDir = DIR_CW;

  stepMotor(primaryDir, SEARCH_STEP_SIZE);
  delay(SETTLE_DELAY_MS);
  uint32_t primaryLight = getUnderPanelPAR();

  if (primaryLight < initialLight) {
    uint32_t currentLight = primaryLight;
    while (currentLight > targetLight) {
      uint32_t prevLight = currentLight;
      stepMotor(primaryDir, SEARCH_STEP_SIZE);
      delay(SETTLE_DELAY_MS);
      currentLight = getUnderPanelPAR();
      if (currentLight >= prevLight) {
        break;
      }
    }
    return;
  }

  // Primary direction did not reduce light: return to start and try opposite direction
  stepMotor(secondaryDir, SEARCH_STEP_SIZE);
  delay(SETTLE_DELAY_MS);

  stepMotor(secondaryDir, SEARCH_STEP_SIZE);
  delay(SETTLE_DELAY_MS);
  uint32_t secondaryLight = getUnderPanelPAR();

  if (secondaryLight < initialLight) {
    uint32_t currentLight = secondaryLight;
    while (currentLight > targetLight) {
      uint32_t prevLight = currentLight;
      stepMotor(secondaryDir, SEARCH_STEP_SIZE);
      delay(SETTLE_DELAY_MS);
      currentLight = getUnderPanelPAR();
      if (currentLight >= prevLight) {
        break;
      }
    }
    return;
  }

  // Neither direction reduced light: return to starting position
  stepMotor(primaryDir, SEARCH_STEP_SIZE);
  delay(SETTLE_DELAY_MS);
}

void setup(void) {
  delay(3000);
  Serial.begin(115200);
  delay(1000);
  Serial.println("SOLAR TRACKING SETUP START");

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);
  releaseCoils();

  if (USE_PWM_ENABLE) {
    pinMode(ENA_PIN, OUTPUT);
    pinMode(ENB_PIN, OUTPUT);
    analogWrite(ENA_PIN, ENABLE_DUTY);
    analogWrite(ENB_PIN, ENABLE_DUTY);
  }

  Wire1.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  for (uint8_t ch = 0; ch < NUM_LIGHT_SENSORS; ch++) {
    tcaSelect(ch);
    if (!as7343.begin(AS7343_I2C_ADDR, &Wire1)) {
      Serial.print("Failed to find AS7343 on channel ");
      Serial.println(ch);
    } else {
      as7343.setGain(AS7343_GAIN_0_5X);
      as7343.setATIME(29);
      as7343.setASTEP(599);
      Serial.print("AS7343 initialized on channel ");
      Serial.println(ch);
    }
  }

  Serial.println("SETUP COMPLETE");
  Serial.println("Timestamp_ms,PAR0_Raw,SmoothedPAR0,UnderPanel_PAR,LowerCutoff_60,Target_70,UpperCutoff_80");
}

void loop(void) {
  uint32_t par0 = getOpenSkyPAR();
  uint32_t underPanelLight = getUnderPanelPAR();

  if (!baselineInitialized) {
    smoothedPAR0 = (float)par0;
    baselineInitialized = true;
  } else {
    smoothedPAR0 = (EMA_ALPHA * (float)par0) + ((1.0f - EMA_ALPHA) * smoothedPAR0);
  }

  uint32_t lowerCutoff = ((uint32_t)smoothedPAR0 * LOWER_CUTOFF_PCT) / 100U;
  uint32_t targetLight = ((uint32_t)smoothedPAR0 * TARGET_RATIO_PCT) / 100U;
  uint32_t upperCutoff = ((uint32_t)smoothedPAR0 * UPPER_CUTOFF_PCT) / 100U;

  Serial.print(millis());
  Serial.print(',');
  Serial.print(par0);
  Serial.print(',');
  Serial.print(smoothedPAR0, 1);
  Serial.print(',');
  Serial.print(underPanelLight);
  Serial.print(',');
  Serial.print(lowerCutoff);
  Serial.print(',');
  Serial.print(targetLight);
  Serial.print(',');
  Serial.println(upperCutoff);

  if (underPanelLight < lowerCutoff) {
    moveTowardLowerPAR(underPanelLight, targetLight);
  } else if (underPanelLight > upperCutoff) {
    moveTowardUpperPAR(underPanelLight, targetLight);
  }

  delay(CHECK_INTERVAL_MS);
}