
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ZMPT101B.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <math.h>
#include <string.h>
#include <WiFi.h>
#include <WebServer.h>

// =====================================================
// 1. LCD - I2C
// =====================================================

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ESP32 I2C
#define SDA_PIN 21
#define SCL_PIN 22

// =====================================================
// 2. CURRENT SENSOR PINS - ACS712 20A
// =====================================================

#define CURRENT_R 35
#define CURRENT_Y 36
#define CURRENT_B 39

// ACS712 20A sensitivity = 100mV/A
const float CURRENT_SENSITIVITY = 0.100;

// 20k and 10k voltage divider
const float CURRENT_DIVIDER = 10.0 / 30.0;

// =====================================================
// 3. VOLTAGE SENSOR PINS - ZMPT101B
// =====================================================

#define VOLTAGE_R 34
#define VOLTAGE_Y 33
#define VOLTAGE_B 32

// Individual calibration calculated from the latest supplied measurements:
// R: meter 264 V, ESP32 208 V; Y: meter 264 V, ESP32 211 V;
// B: meter 264 V, ESP32 219 V. Verify meter readings are phase-to-neutral.
const float VOLTAGE_SENSITIVITY_R = 914;
const float VOLTAGE_SENSITIVITY_Y = 914;
const float VOLTAGE_SENSITIVITY_B = 918;

// Zero-reading deadbands for residual sensor noise.
// These are NOT substitutes for individual sensor calibration.
// Currents below 0.30 A and voltages below 20 V will display as zero.
const float VOLTAGE_ZERO_DEADBAND = 20.0;
const float CURRENT_ZERO_DEADBAND = 0.30;

float cleanVoltage(float voltage) {
  if (!isfinite(voltage) || voltage < VOLTAGE_ZERO_DEADBAND) {
    return 0.0;
  }
  return voltage;
}

float cleanCurrent(float current) {
  if (!isfinite(current) || current < CURRENT_ZERO_DEADBAND) {
    return 0.0;
  }
  return current;
}

ZMPT101B sensorR(VOLTAGE_R, 50.0);
ZMPT101B sensorY(VOLTAGE_Y, 50.0);
ZMPT101B sensorB(VOLTAGE_B, 50.0);

// =====================================================
// 4. DS18B20 TEMPERATURE SENSORS
// =====================================================

#define STATOR_PIN 25
#define AMBIENT_PIN 26

OneWire wireStator(STATOR_PIN);
OneWire wireAmbient(AMBIENT_PIN);

DallasTemperature statorSensor(&wireStator);
DallasTemperature ambientSensor(&wireAmbient);

const unsigned long TEMP_CONVERSION_TIME = 200;
const unsigned long TEMP_UPDATE_INTERVAL = 250;

unsigned long tempRequestAt = 0;
unsigned long lastTempUpdate = 0;

bool tempConversionPending = false;
bool sensorsOK = false;

float statorTemp = NAN;
float ambientTemp = NAN;

bool temperatureErrorTimer = false;
unsigned long temperatureErrorAt = 0;

const unsigned long SENSOR_ERROR_CONFIRM = 2000;

// =====================================================
// 5. RELAY AND BUZZER
// =====================================================

#define RELAY_PIN 27
#define AUTO_START_PIN 14
#define BUZZER_PIN 23

// Verify relay module polarity
const int RELAY_ON = HIGH;
const int RELAY_OFF = LOW;

const unsigned long AUTO_START_PULSE = 1000;

bool autoStartPulseActive = false;
unsigned long autoStartAt = 0;

// =====================================================
// 6. CALIBRATION AND MOTOR SETTINGS
// =====================================================

const float RATED_CURRENT = 1.30;
const float OVERLOAD_LIMIT = 1.50;

// OBJECTIVE 3: DOL START-UP INRUSH DISCRIMINATION
// Provisional settings: verify using the actual motor's measured
// starting-current waveform and acceleration time before operation.
const float DOL_START_DETECT_CURRENT = 0.35;  // A, on at least 2 phases
const float DOL_INRUSH_LIMIT = 6.0 * RATED_CURRENT; // 7.8 A
const unsigned long DOL_STARTUP_WINDOW = 2000; // 2 seconds
const unsigned long DOL_INRUSH_CONFIRM_TIME = 100;
const unsigned long DOL_STOP_CONFIRM_TIME = 1000;
const float DOL_STOP_CURRENT = 0.20; // A on all 3 phases

const float PHASE_LOSS_LIMIT = 180.0;
const float UNBALANCE_LIMIT = 5.0;

// Voltage sensor calibration must be verified
// individually against a true-RMS meter.

// =====================================================
// 7. TEMPERATURE PROTECTION
// =====================================================

const float TEMP_WARNING = 35.0;
const float TEMP_TRIP = 38.0;
const float TEMP_RESET = 33.0;

// =====================================================
// 8. TWO-NODE LPTN MODEL
// =====================================================

// Demonstration LPTN parameters for the bulb-based prototype.
// The DS18B20 near the bulb provides the measured stator-temperature
// input; rotor temperature remains a theoretical model estimate.
// These values are illustrative assumptions, NOT experimentally
// identified parameters for a physical induction motor.
//
// For a short, approximately 5-minute classroom demonstration, the
// rotor thermal capacitance is set to 180 J/°C. With R_GAP = 1.05,
// the simple rotor-to-stator time-constant estimate is about 3.2 minutes.
// This is an accelerated demonstration assumption, NOT a measured motor
// property. The model still does not force rotor temperature above stator:
// the rotor estimate can lag during rapid stator heating.

const float LPTN_R_GAP = 1.05;
const float LPTN_R_AMBIENT = 0.495;

const float LPTN_C_ROTOR = 25.0;
const float LPTN_C_STATOR = 2530.0;

const float LPTN_P_ROTOR_NOMINAL = 33.3;
const float LPTN_P_STATOR_NOMINAL = 100.0;

const float LPTN_THD_CORRECTION_FACTOR = 1.0;

const float LPTN_STATOR_MEASUREMENT_TAU = 1.0;

float lptnRotorTemp = NAN;
float lptnStatorTemp = NAN;

float lptnRotorLoss = 0;
float lptnStatorLoss = 0;

unsigned long lptnLastUpdate = 0;
bool lptnInitialized = false;

// =====================================================
// 9. TIMING SETTINGS
// =====================================================
 
const unsigned long STARTUP_TIME = 5000;

const unsigned long PHASE_CONFIRM_TIME = 1000;
const unsigned long OVERLOAD_CONFIRM_TIME = 1000;
const unsigned long TEMP_CONFIRM_TIME = 5000;

const unsigned long RECOVERY_TIME = 3000;
// Recovery conditions must remain healthy continuously before countdown starts.
const unsigned long RECOVERY_STABLE_TIME = 1000;

// Keep the original trip and fault reason visible before showing recovery status.
const unsigned long TRIP_DISPLAY_TIME = 2000;

// Recovery warning and countdown are the SAME 3 seconds.
const unsigned long DISPLAY_INTERVAL = 3000;
const unsigned long SERIAL_INTERVAL = 3000;

// =====================================================
// 10. MEASUREMENTS
// =====================================================

float voltageR = 0;
float voltageY = 0;
float voltageB = 0;

float currentR = 0;
float currentY = 0;
float currentB = 0;

float averageVoltage = 0;
float unbalance = 0;             // Instantaneous displayed unbalance
float recoveryUnbalance = 100.0; // Smoothed value used only for recovery qualification
bool unbalanceFilterInitialized = false;

// =====================================================
// 11. SYSTEM STATES
// =====================================================

bool faultLatched = false;
bool startupComplete = false;

bool phaseTimer = false;
bool overloadTimer = false;
bool tempTimer = false;
bool rotorTempTimer = false;

bool dolStartupActive = false;
bool dolMotorRunning = false;
bool dolStopTimer = false;
bool dolInrushTimer = false;

bool recoveryTimer = false;
bool recoveryReadyTimer = false;

bool warningActive = false;
bool tempWarningActive = false;
bool rotorTempWarningActive = false;

unsigned long startupAt = 0;
unsigned long phaseAt = 0;
unsigned long overloadAt = 0;
unsigned long tempAt = 0;
unsigned long rotorTempAt = 0;

unsigned long dolStartupAt = 0;
unsigned long dolStopAt = 0;
unsigned long dolInrushAt = 0;

unsigned long recoveryAt = 0;
unsigned long faultDisplayAt = 0;
unsigned long recoveryReadyAt = 0;
unsigned long warningAt = 0;

unsigned long buzzerAt = 0;
unsigned long displayAt = 0;
unsigned long serialAt = 0;

bool buzzerState = false;

int displayPage = 0;

char faultReason[32] = "NONE";

// =====================================================
// 12. CURRENT RMS MEASUREMENT
// =====================================================

float readCurrent(int pin) {

  unsigned long start = micros();

  double sum = 0;
  double sumSquares = 0;

  unsigned long count = 0;

  // Sample approximately one complete 50Hz cycle.
  while ((unsigned long)(micros() - start) < 20000) {

    float value = analogReadMilliVolts(pin);

    sum += value;
    sumSquares += (double)value * value;

    count++;
  }

  if (count < 2) return 0;

  double mean = sum / count;

  double variance =
    (sumSquares / count) - mean * mean;

  if (variance < 0) variance = 0;

  float adcRMS = sqrt(variance);

  // Undo the 20k/10k voltage divider.
  float sensorRMS = adcRMS / CURRENT_DIVIDER;

  // ACS712 20A sensitivity = 0.100 V/A.
  float current =
    (sensorRMS / 1000.0) / CURRENT_SENSITIVITY;

  return current;
}

// =====================================================
// 13. ASYNCHRONOUS DS18B20 TEMPERATURE READING
// =====================================================

bool validTemperature(float t) {

  return isfinite(t) &&
         t != DEVICE_DISCONNECTED_C &&
         t >= -55.0 &&
         t <= 125.0 &&
         fabs(t - 85.0) > 0.01;
}

void requestTemperatureConversion() {

  if (tempConversionPending) return;

  statorSensor.requestTemperatures();
  ambientSensor.requestTemperatures();

  tempRequestAt = millis();

  tempConversionPending = true;
}

void updateTemperatures() {

  unsigned long now = millis();

  // Wait for the previous conversion without blocking the main loop.
  if (tempConversionPending) {

    if (now - tempRequestAt < TEMP_CONVERSION_TIME) {
      return;
    }

    float newStator =
      statorSensor.getTempCByIndex(0);

    float newAmbient =
      ambientSensor.getTempCByIndex(0);

    if (validTemperature(newStator)) {
      statorTemp = newStator;
    } else {
      statorTemp = NAN;
    }

    if (validTemperature(newAmbient)) {
      ambientTemp = newAmbient;
    } else {
      ambientTemp = NAN;
    }

    sensorsOK =
      validTemperature(statorTemp) &&
      validTemperature(ambientTemp);

    tempConversionPending = false;
    lastTempUpdate = now;
  }

  if (!tempConversionPending &&
      now - lastTempUpdate >= TEMP_UPDATE_INTERVAL) {

    requestTemperatureConversion();
  }
}

// =====================================================
// 14. TEMPERATURE SENSOR FAULT CHECK
// =====================================================

void checkTemperatureSensors() {

  if (sensorsOK) {

    temperatureErrorTimer = false;

    return;
  }

  if (!startupComplete) return;

  if (!temperatureErrorTimer) {

    temperatureErrorAt = millis();

    temperatureErrorTimer = true;
  }

  if (millis() - temperatureErrorAt >= SENSOR_ERROR_CONFIRM) {

    if (!validTemperature(statorTemp) &&
        !validTemperature(ambientTemp)) {

      tripSystem("BOTH TEMP SENSORS");
    }
    else if (!validTemperature(statorTemp)) {

      tripSystem("STATOR SENSOR");
    }
    else {

      tripSystem("AMBIENT SENSOR");
    }
  }
}

// =====================================================
// 15. VOLTAGE UNBALANCE
// =====================================================

void calculateUnbalance() {

  // Do not update the calculation from invalid or missing phase readings.
  if (!isfinite(voltageR) || !isfinite(voltageY) ||
      !isfinite(voltageB) || voltageR <= 0 ||
      voltageY <= 0 || voltageB <= 0) {
    unbalance = 100.0;
    recoveryUnbalance = 100.0;
    unbalanceFilterInitialized = false;
    return;
  }

  averageVoltage =
    (voltageR + voltageY + voltageB) / 3.0;

  if (!isfinite(averageVoltage) || averageVoltage <= 0) {
    unbalance = 100.0;
    recoveryUnbalance = 100.0;
    unbalanceFilterInitialized = false;
    return;
  }

  float dR = fabs(voltageR - averageVoltage);
  float dY = fabs(voltageY - averageVoltage);
  float dB = fabs(voltageB - averageVoltage);

  unbalance =
    (fmax(dR, fmax(dY, dB)) / averageVoltage) * 100.0;

  // Smooth short measurement fluctuations for recovery qualification.
  // The displayed/serial unbalance remains the instantaneous calculation.
  const float UNBALANCE_FILTER_ALPHA = 0.20;
  if (!unbalanceFilterInitialized) {
    recoveryUnbalance = unbalance;
    unbalanceFilterInitialized = true;
  } else {
    recoveryUnbalance +=
      UNBALANCE_FILTER_ALPHA * (unbalance - recoveryUnbalance);
  }
}

// =====================================================
// 16. LPTN HEAT INPUTS
// =====================================================

void calculateLPTNLosses() {

  float averageCurrent =
    (currentR + currentY + currentB) / 3.0;

  if (averageCurrent < 0) averageCurrent = 0;

  float loadRatio = averageCurrent / RATED_CURRENT;

  if (loadRatio > 2.0) loadRatio = 2.0;

  float loadFactor = loadRatio * loadRatio;

  lptnRotorLoss =
    LPTN_P_ROTOR_NOMINAL *
    loadFactor *
    LPTN_THD_CORRECTION_FACTOR;

  lptnStatorLoss =
    LPTN_P_STATOR_NOMINAL *
    loadFactor *
    LPTN_THD_CORRECTION_FACTOR;
}

// =====================================================
// 17. CONTINUOUS LPTN MODEL
// =====================================================

void updateLPTN() {

  if (!sensorsOK) {

    lptnInitialized = false;

    lptnLastUpdate = millis();

    return;
  }

  unsigned long now = millis();

  if (!lptnInitialized) {

    lptnRotorTemp = statorTemp;
    lptnStatorTemp = statorTemp;

    lptnLastUpdate = now;

    lptnInitialized = true;

    calculateLPTNLosses();

    return;
  }

  float dt = (now - lptnLastUpdate) / 1000.0;

  lptnLastUpdate = now;

  if (dt <= 0 || dt > 2.0) return;

  calculateLPTNLosses();

  // Continuously correct the stator model using measured temperature.
  float correctionAlpha =
    dt / (LPTN_STATOR_MEASUREMENT_TAU + dt);

  lptnStatorTemp +=
    correctionAlpha * (statorTemp - lptnStatorTemp);

  float rotorToStatorHeat =
    (lptnRotorTemp - lptnStatorTemp) / LPTN_R_GAP;

  float statorToAmbientHeat =
    (lptnStatorTemp - ambientTemp) / LPTN_R_AMBIENT;

  float dRotorTemp =
    (lptnRotorLoss - rotorToStatorHeat) / LPTN_C_ROTOR;

  float dStatorTemp =
    (lptnStatorLoss + rotorToStatorHeat -
     statorToAmbientHeat) / LPTN_C_STATOR;

  float nextRotorTemp =
    lptnRotorTemp + dt * dRotorTemp;

  float nextStatorTemp =
    lptnStatorTemp + dt * dStatorTemp;

  if (isfinite(nextRotorTemp) &&
      isfinite(nextStatorTemp) &&
      nextRotorTemp > -40 &&
      nextRotorTemp < 200 &&
      nextStatorTemp > -40 &&
      nextStatorTemp < 200) {

    lptnRotorTemp = nextRotorTemp;
    lptnStatorTemp = nextStatorTemp;
  }
}

// =====================================================
// 18. BUZZER
// =====================================================

void stopBuzzer() {

  buzzerState = false;

  digitalWrite(BUZZER_PIN, LOW);
}

void updateBuzzer() {

  if (!warningActive &&
      !tempWarningActive &&
      !rotorTempWarningActive) {

    stopBuzzer();

    return;
  }

  if (millis() - buzzerAt >= 250) {

    buzzerAt = millis();

    buzzerState = !buzzerState;

    digitalWrite(
      BUZZER_PIN,
      buzzerState ? HIGH : LOW
    );
  }
}

// =====================================================
// 19. AUTOMATIC START PULSE
// =====================================================

void beginAutomaticStart() {

  digitalWrite(AUTO_START_PIN, RELAY_ON);

  autoStartAt = millis();

  autoStartPulseActive = true;

  Serial.println("AUTOMATIC START PULSE");
}

void updateAutomaticStart() {

  if (autoStartPulseActive &&
      millis() - autoStartAt >= AUTO_START_PULSE) {

    digitalWrite(AUTO_START_PIN, RELAY_OFF);

    autoStartPulseActive = false;

    Serial.println("AUTOMATIC START PULSE ENDED");
  }
}

// =====================================================
// 20. SYSTEM TRIP
// =====================================================

void tripSystem(const char *reason) {

  if (faultLatched) return;

  faultLatched = true;
  faultDisplayAt = millis();  // Start the trip-screen hold timer.

  digitalWrite(RELAY_PIN, RELAY_OFF);
  digitalWrite(AUTO_START_PIN, RELAY_OFF);

  autoStartPulseActive = false;

  warningActive = false;
  tempWarningActive = false;
  rotorTempWarningActive = false;

  recoveryTimer = false;
  recoveryReadyTimer = false;

  stopBuzzer();

  strncpy(
    faultReason,
    reason,
    sizeof(faultReason) - 1
  );

  faultReason[sizeof(faultReason) - 1] = '\0';

  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("SYSTEM TRIPPED");

  lcd.setCursor(0, 1);
  lcd.print(faultReason);

  Serial.print("SYSTEM TRIPPED: ");
  Serial.println(faultReason);
}

// =====================================================
// 21. RECOVERY CONDITIONS
// =====================================================

const char* recoveryBlockReason() {
  // Report temperature blockers before voltage unbalance so a hot motor
  // is not hidden by a secondary recovery condition on the LCD.
  if (!sensorsOK || !isfinite(statorTemp) || !isfinite(ambientTemp))
    return "TEMP SENSOR";

  if (!lptnInitialized || !isfinite(lptnRotorTemp))
    return "ROTOR MODEL";

  if (statorTemp >= TEMP_RESET)
    return "STATOR HOT";

  if (lptnRotorTemp >= TEMP_RESET)
    return "ROTOR HOT";

  if (!isfinite(voltageR) || !isfinite(voltageY) || !isfinite(voltageB))
    return "BAD VOLTAGE";

  if (voltageR < PHASE_LOSS_LIMIT || voltageY < PHASE_LOSS_LIMIT ||
      voltageB < PHASE_LOSS_LIMIT)
    return "PHASE VOLTAGE";

  if (!isfinite(currentR) || !isfinite(currentY) || !isfinite(currentB))
    return "BAD CURRENT";

  if (currentR >= OVERLOAD_LIMIT || currentY >= OVERLOAD_LIMIT ||
      currentB >= OVERLOAD_LIMIT)
    return "HIGH CURRENT";

  if (!isfinite(recoveryUnbalance) || recoveryUnbalance > UNBALANCE_LIMIT)
    return "VOLT UNBALANCE";

  return "NONE";
}

bool conditionsSafe() {
  return strcmp(recoveryBlockReason(), "NONE") == 0;
}

// =====================================================
// 22. AUTOMATIC RECOVERY - STABLE CHECK + 3-SECOND COUNTDOWN
// =====================================================

void automaticRecovery() {

  // Do not overwrite the trip screen immediately. Keep the fault reason
  // visible for TRIP_DISPLAY_TIME after the trip occurs.
  if (millis() - faultDisplayAt < TRIP_DISPLAY_TIME) {
    return;
  }

  const char* blockReason = recoveryBlockReason();

  // Print a complete snapshot whenever the recovery blocker changes.
  static char previousBlockReason[24] = "";
  if (strcmp(previousBlockReason, blockReason) != 0) {
    strncpy(previousBlockReason, blockReason, sizeof(previousBlockReason) - 1);
    previousBlockReason[sizeof(previousBlockReason) - 1] = '\0';

    Serial.print("RECOVERY BLOCK: "); Serial.println(blockReason);
    Serial.print("VOLTAGES R/Y/B: ");
    Serial.print(voltageR, 1); Serial.print(" / ");
    Serial.print(voltageY, 1); Serial.print(" / ");
    Serial.println(voltageB, 1);
    Serial.print("UNBALANCE INSTANT / FILTERED: ");
    Serial.print(unbalance, 2); Serial.print("% / ");
    Serial.print(recoveryUnbalance, 2); Serial.println("%");
    Serial.print("STATOR / ROTOR TEMP: ");
    Serial.print(statorTemp, 1); Serial.print(" C / ");
    Serial.print(lptnRotorTemp, 1); Serial.println(" C");
    Serial.print("CURRENTS R/Y/B: ");
    Serial.print(currentR, 2); Serial.print(" / ");
    Serial.print(currentY, 2); Serial.print(" / ");
    Serial.println(currentB, 2);
  }

  // Any unsafe condition cancels both qualification and countdown.
  if (strcmp(blockReason, "NONE") != 0) {
    recoveryReadyTimer = false;
    recoveryTimer = false;
    warningActive = false;
    stopBuzzer();

    lcd.setCursor(0, 0);
    lcd.print("RECOVERY WAIT   ");
    lcd.setCursor(0, 1);
    lcd.print("                ");
    lcd.setCursor(0, 1);
    lcd.print(blockReason);
    return;
  }

  // Require all recovery conditions to remain healthy for 1 second.
  if (!recoveryReadyTimer) {
    recoveryReadyAt = millis();
    recoveryReadyTimer = true;
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("CHECKING SAFE");
    lcd.setCursor(0, 1);
    lcd.print("PLEASE WAIT");
    return;
  }

  if (!recoveryTimer &&
      millis() - recoveryReadyAt < RECOVERY_STABLE_TIME) {
    return;
  }

  // Start the 3-second countdown only after stable healthy conditions.
  if (!recoveryTimer) {
    recoveryAt = millis();
    recoveryTimer = true;
    warningActive = true;
    buzzerAt = millis();
    buzzerState = true;
    digitalWrite(BUZZER_PIN, HIGH);
    lcd.clear();
    Serial.println("RECOVERY CONDITIONS STABLE");
    Serial.println("3 SECOND RESTORATION COUNTDOWN STARTED");
  }

  updateBuzzer();

  unsigned long elapsed = millis() - recoveryAt;

  if (elapsed < RECOVERY_TIME) {
    unsigned long remaining =
      (RECOVERY_TIME - elapsed + 999) / 1000;

    lcd.setCursor(0, 0);
    lcd.print("WARNING RESTORE ");
    lcd.setCursor(0, 1);
    lcd.print("LOAD IN ");
    lcd.print(remaining);
    lcd.print(" SEC   ");
    return;
  }

  // Final safety check immediately before re-energising the control output.
  if (!conditionsSafe()) {
    recoveryReadyTimer = false;
    recoveryTimer = false;
    warningActive = false;
    stopBuzzer();
    return;
  }

  faultLatched = false;
  strcpy(faultReason, "NONE");

  phaseTimer = false;
  overloadTimer = false;
  tempTimer = false;
  rotorTempTimer = false;
  recoveryReadyTimer = false;
  recoveryTimer = false;
  warningActive = false;

  stopBuzzer();
  digitalWrite(RELAY_PIN, RELAY_ON);
  beginAutomaticStart();
  startupComplete = true;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("AUTO RECOVERED");
  lcd.setCursor(0, 1);
  lcd.print("LOAD RESTORED");

  Serial.println("MOTOR RESTORED");
}

// =====================================================
// 23. PHASE LOSS DETECTION
// =====================================================

bool detectPhaseLoss() {

  bool lost =
    voltageR < PHASE_LOSS_LIMIT ||
    voltageY < PHASE_LOSS_LIMIT ||
    voltageB < PHASE_LOSS_LIMIT;

  if (!lost) {

    phaseTimer = false;

    return false;
  }

  if (!phaseTimer) {

    phaseAt = millis();

    phaseTimer = true;
  }

  return millis() - phaseAt >= PHASE_CONFIRM_TIME;
}

// =====================================================
// 24A. DOL START-UP INRUSH DISCRIMINATION
// =====================================================

void updateDOLStartDetection() {

  uint8_t phasesAboveStart =
    (currentR >= DOL_START_DETECT_CURRENT ? 1 : 0) +
    (currentY >= DOL_START_DETECT_CURRENT ? 1 : 0) +
    (currentB >= DOL_START_DETECT_CURRENT ? 1 : 0);

  bool startDetected = phasesAboveStart >= 2;

  bool allPhasesStopped =
    currentR <= DOL_STOP_CURRENT &&
    currentY <= DOL_STOP_CURRENT &&
    currentB <= DOL_STOP_CURRENT;

  // Detect a new DOL start after the motor was stopped.
  if (startupComplete &&
      startDetected &&
      !dolMotorRunning &&
      !dolStartupActive &&
      !faultLatched) {

    dolStartupActive = true;
    dolMotorRunning = true;
    dolStartupAt = millis();
    dolInrushTimer = false;
    overloadTimer = false;

    Serial.println("DOL MOTOR START DETECTED");
    Serial.println("INRUSH DISCRIMINATION ACTIVE");
  }

  // End the start-up window and restore normal overload protection.
  if (dolStartupActive &&
      millis() - dolStartupAt >= DOL_STARTUP_WINDOW) {

    dolStartupActive = false;
    dolInrushTimer = false;
    overloadTimer = false;

    Serial.println("DOL START-UP WINDOW ENDED");
    Serial.println("NORMAL OVERLOAD PROTECTION ACTIVE");
  }

  // Re-arm start detection after all phases remain near zero.
  if (allPhasesStopped) {

    if (!dolStopTimer) {
      dolStopAt = millis();
      dolStopTimer = true;
    }

    if (millis() - dolStopAt >= DOL_STOP_CONFIRM_TIME) {
      dolMotorRunning = false;
      dolStartupActive = false;
      dolInrushTimer = false;
    }

  } else {
    dolStopTimer = false;
  }
}

// =====================================================
// 24. OVERCURRENT DETECTION
// =====================================================

bool detectOverload() {

  if (!startupComplete) {
    overloadTimer = false;
    dolInrushTimer = false;
    return false;
  }

  float maximumPhaseCurrent =
    fmax(currentR, fmax(currentY, currentB));

  // During DOL acceleration, permit temporary current up to
  // six times rated current. Excess above that limit must persist
  // for the confirmation time before an overcurrent trip occurs.
  if (dolStartupActive) {

    if (maximumPhaseCurrent <= DOL_INRUSH_LIMIT) {
      dolInrushTimer = false;
      return false;
    }

    if (!dolInrushTimer) {
      dolInrushAt = millis();
      dolInrushTimer = true;
    }

    return millis() - dolInrushAt >= DOL_INRUSH_CONFIRM_TIME;
  }

  // Normal overload protection after the DOL start-up window.
  dolInrushTimer = false;

  bool overload =
    currentR > OVERLOAD_LIMIT ||
    currentY > OVERLOAD_LIMIT ||
    currentB > OVERLOAD_LIMIT;

  if (!overload) {
    overloadTimer = false;
    return false;
  }

  if (!overloadTimer) {
    overloadAt = millis();
    overloadTimer = true;
  }

  return millis() - overloadAt >= OVERLOAD_CONFIRM_TIME;
}

// =====================================================
// 25. STATOR TEMPERATURE PROTECTION
// =====================================================

bool detectTemperatureFault() {

  if (!startupComplete || statorTemp < TEMP_TRIP) {

    tempTimer = false;

    return false;
  }

  if (!tempTimer) {

    tempAt = millis();

    tempTimer = true;
  }

  return millis() - tempAt >= TEMP_CONFIRM_TIME;
}

// =====================================================
// 26. ROTOR TEMPERATURE PROTECTION
// =====================================================

bool detectRotorTemperatureFault() {

  if (!startupComplete ||
      !lptnInitialized ||
      lptnRotorTemp < TEMP_TRIP) {

    rotorTempTimer = false;

    return false;
  }

  if (!rotorTempTimer) {

    rotorTempAt = millis();

    rotorTempTimer = true;
  }

  return millis() - rotorTempAt >= TEMP_CONFIRM_TIME;
}

// =====================================================
// 27. TEMPERATURE WARNINGS
// =====================================================

void checkTemperatureWarning() {

  if (!sensorsOK || faultLatched) {

    tempWarningActive = false;
    rotorTempWarningActive = false;

    return;
  }

  bool statorWarning =
    statorTemp >= TEMP_WARNING &&
    statorTemp < TEMP_TRIP;

  bool rotorWarning =
    lptnInitialized &&
    lptnRotorTemp >= TEMP_WARNING &&
    lptnRotorTemp < TEMP_TRIP;

  tempWarningActive = statorWarning;

  rotorTempWarningActive = rotorWarning;

}

// =====================================================
// 28. LCD DISPLAY
// =====================================================

void displayReadings() {

  if (faultLatched || warningActive) return;

  if (millis() - displayAt < DISPLAY_INTERVAL) return;

  displayAt = millis();

  lcd.clear();

  // PAGE 0: ESTIMATED ROTOR TEMPERATURE
  if (displayPage == 0) {

    lcd.setCursor(0, 0);
    lcd.print("ROTOR ESTIMATED");

    lcd.setCursor(0, 1);
    lcd.print("TEMP: ");

    if (lptnInitialized) {
      lcd.print(lptnRotorTemp, 1);
    } else {
      lcd.print("--.-");
    }

    lcd.print((char)223);
    lcd.print("C");
  }

  // PAGE 1: MEASURED STATOR TEMPERATURE
  else if (displayPage == 1) {

    lcd.setCursor(0, 0);
    lcd.print("STATOR MEASURED");

    lcd.setCursor(0, 1);
    lcd.print("TEMP: ");
    lcd.print(statorTemp, 1);
    lcd.print((char)223);
    lcd.print("C");
  }

  // PAGE 2: AMBIENT TEMPERATURE
  else if (displayPage == 2) {

    lcd.setCursor(0, 0);
    lcd.print("AMBIENT TEMP");

    lcd.setCursor(0, 1);
    lcd.print(ambientTemp, 1);
    lcd.print((char)223);
    lcd.print("C");
  }

  // PAGE 3: VOLTAGES
  else if (displayPage == 3) {

    lcd.setCursor(0, 0);
    lcd.print("R:");
    lcd.print(voltageR, 0);
    lcd.print(" Y:");
    lcd.print(voltageY, 0);

    lcd.setCursor(0, 1);
    lcd.print("B:");
    lcd.print(voltageB, 0);
    lcd.print(" V");
  }

  // PAGE 4: CURRENTS
  else {

    lcd.setCursor(0, 0);
    lcd.print("R:");
    lcd.print(currentR, 2);
    lcd.print(" Y:");
    lcd.print(currentY, 2);

    lcd.setCursor(0, 1);
    lcd.print("B:");
    lcd.print(currentB, 2);
    lcd.print(" A");
  }

  displayPage = (displayPage + 1) % 5;
}

// =====================================================
// 29. SERIAL MONITOR
// =====================================================

void printReadings() {

  if (millis() - serialAt < SERIAL_INTERVAL) return;

  serialAt = millis();

  Serial.println("----------------------------");

  Serial.print("VOLTAGES: ");
  Serial.print(voltageR);
  Serial.print(" / ");
  Serial.print(voltageY);
  Serial.print(" / ");
  Serial.println(voltageB);

  Serial.print("CURRENTS: ");
  Serial.print(currentR);
  Serial.print(" / ");
  Serial.print(currentY);
  Serial.print(" / ");
  Serial.println(currentB);

  Serial.print("DOL INRUSH DISCRIMINATION: ");
  Serial.println(dolStartupActive ? "ACTIVE" : "INACTIVE");

  Serial.print("STATOR TEMP: ");
  Serial.println(statorTemp);

  Serial.print("AMBIENT TEMP: ");
  Serial.println(ambientTemp);

  Serial.print("ROTOR ESTIMATED TEMP: ");

  if (lptnInitialized) {
    Serial.println(lptnRotorTemp, 2);
  } else {
    Serial.println("NOT INITIALIZED");
  }

  Serial.print("VOLTAGE UNBALANCE: ");
  Serial.print(unbalance);
  Serial.println("%");

  Serial.print("SENSORS: ");
  Serial.println(sensorsOK ? "OK" : "ERROR");

  Serial.print("SYSTEM: ");

  if (faultLatched) {
    Serial.println(faultReason);
  } else if (warningActive) {
    Serial.println("RESTORATION COUNTDOWN");
  } else {
    Serial.println("NORMAL");
  }

  Serial.println("----------------------------");
}


// =====================================================
// 29A. OFFLINE WI-FI DASHBOARD
// =====================================================

const char* AP_SSID = "MOTOR_MONITOR";
const char* AP_PASSWORD = "Motor@1234";

WebServer server(80);

const char DASHBOARD_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Three-Phase Motor Monitoring</title>
<style>
*{box-sizing:border-box}
body{margin:0;font-family:Arial,sans-serif;background:#eef2f7;color:#172033}
header{background:#142d4e;color:white;padding:22px 14px;text-align:center}
header h1{font-size:22px;margin:0 0 7px}
header p{margin:0;color:#d6e2f0;font-size:13px}
main{max-width:1050px;margin:auto;padding:16px}
.status{padding:14px;border-radius:10px;text-align:center;font-weight:bold;margin-bottom:14px;background:#e4eaf2;color:#34445c}
.status.ok{background:#d9f6e2;color:#176b36}
.status.warn{background:#fff1c9;color:#805600}
.status.fault{background:#ffe0e0;color:#a21d1d}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:12px}
.card{background:white;border-radius:12px;padding:16px;box-shadow:0 2px 8px #142d4e12}
.card h3{font-size:13px;color:#65748b;margin:0 0 10px}
.value{font-size:25px;font-weight:bold;color:#142d4e}
.unit{font-size:13px;color:#65748b}
.section{font-size:16px;margin:22px 0 10px}
.info{background:white;border-radius:12px;padding:16px;margin-top:12px;line-height:1.8}
.small{font-size:12px;color:#6b7789;text-align:center;margin:18px 0}
</style>
</head>
<body>
<header>
<h1>THREE-PHASE MOTOR</h1>
<p>MONITORING AND PROTECTION SYSTEM | ESP32-WROOM32</p>
</header>
<main>
<div id="systemStatus" class="status">Connecting to ESP32...</div>
<h2 class="section">Phase voltage</h2>
<div class="grid">
<div class="card"><h3>R PHASE</h3><span id="vr" class="value">--</span> <span class="unit">V</span></div>
<div class="card"><h3>Y PHASE</h3><span id="vy" class="value">--</span> <span class="unit">V</span></div>
<div class="card"><h3>B PHASE</h3><span id="vb" class="value">--</span> <span class="unit">V</span></div>
</div>
<h2 class="section">Phase current</h2>
<div class="grid">
<div class="card"><h3>R PHASE</h3><span id="ir" class="value">--</span> <span class="unit">A</span></div>
<div class="card"><h3>Y PHASE</h3><span id="iy" class="value">--</span> <span class="unit">A</span></div>
<div class="card"><h3>B PHASE</h3><span id="ib" class="value">--</span> <span class="unit">A</span></div>
</div>
<h2 class="section">Temperature monitoring</h2>
<div class="grid">
<div class="card"><h3>STATOR (MEASURED)</h3><span id="stator" class="value">--</span> <span class="unit">°C</span></div>
<div class="card"><h3>ROTOR (LPTN ESTIMATE)</h3><span id="rotor" class="value">--</span> <span class="unit">°C</span></div>
<div class="card"><h3>AMBIENT</h3><span id="ambient" class="value">--</span> <span class="unit">°C</span></div>
</div>
<div class="info">
<strong>Protection information</strong><br>
Voltage unbalance: <span id="unbalance">--</span>%<br>
Temperature sensors: <span id="sensors">--</span><br>
DOL inrush discrimination: <span id="dol">--</span><br>
Protection state: <span id="protection">--</span><br>
Fault: <span id="fault">--</span><br>
Last update: <span id="updated">--</span>
</div>
<p class="small">Local offline dashboard. No internet, cloud or external broker required.</p>
</main>
<script>
function show(id,value,digits=1){
  document.getElementById(id).textContent =
    (value===null || value===undefined || !Number.isFinite(Number(value))) ? "--" : Number(value).toFixed(digits);
}
async function refreshData(){
  try{
    const response=await fetch('/data',{cache:'no-store'});
    if(!response.ok) throw new Error('HTTP '+response.status);
    const d=await response.json();
    show('vr',d.voltageR,1); show('vy',d.voltageY,1); show('vb',d.voltageB,1);
    show('ir',d.currentR,2); show('iy',d.currentY,2); show('ib',d.currentB,2);
    show('stator',d.statorTemp,1); show('rotor',d.rotorTemp,1); show('ambient',d.ambientTemp,1);
    show('unbalance',d.unbalance,2);
    document.getElementById('sensors').textContent=d.sensorsOK?'OK':'ERROR';
    document.getElementById('dol').textContent=d.dolStartupActive?'ACTIVE':'INACTIVE';
    document.getElementById('protection').textContent=d.protectionState;
    document.getElementById('fault').textContent=d.faultReason;
    document.getElementById('updated').textContent=new Date().toLocaleTimeString();
    const box=document.getElementById('systemStatus');
    box.textContent=d.systemMessage;
    box.className='status '+(d.faultLatched?'fault':(d.warningActive||d.tempWarningActive||d.rotorTempWarningActive?'warn':'ok'));
  }catch(e){
    const box=document.getElementById('systemStatus');
    box.textContent='Dashboard connection lost. Reconnect to MOTOR_MONITOR.';
    box.className='status fault';
  }
}
refreshData();
setInterval(refreshData,1000);
</script>
</body>
</html>
)HTML";

String jsonNumber(float value, uint8_t decimals) {
  if (!isfinite(value)) return "null";
  return String(value, (unsigned int)decimals);
}

void handleDashboard() {
  server.send_P(200, "text/html", DASHBOARD_HTML);
}

void handleDashboardData() {
  String state;
  String message;

  if (faultLatched) {
    state = "TRIPPED";
    message = "SYSTEM TRIPPED";
  } else if (!startupComplete) {
    state = "STARTING";
    message = "SYSTEM INITIALIZING";
  } else if (warningActive) {
    state = "RECOVERY COUNTDOWN";
    message = "WARNING: AUTOMATIC RESTORATION COUNTDOWN";
  } else if (tempWarningActive || rotorTempWarningActive) {
    state = "TEMPERATURE WARNING";
    message = "TEMPERATURE WARNING";
  } else {
    state = "NORMAL";
    message = "SYSTEM NORMAL";
  }

  String json = "{";
  json += "\"voltageR\":" + jsonNumber(voltageR, 2) + ",";
  json += "\"voltageY\":" + jsonNumber(voltageY, 2) + ",";
  json += "\"voltageB\":" + jsonNumber(voltageB, 2) + ",";
  json += "\"currentR\":" + jsonNumber(currentR, 3) + ",";
  json += "\"currentY\":" + jsonNumber(currentY, 3) + ",";
  json += "\"currentB\":" + jsonNumber(currentB, 3) + ",";
  json += "\"statorTemp\":" + jsonNumber(statorTemp, 2) + ",";
  json += "\"ambientTemp\":" + jsonNumber(ambientTemp, 2) + ",";
  json += "\"rotorTemp\":" + jsonNumber(lptnInitialized ? lptnRotorTemp : NAN, 2) + ",";
  json += "\"unbalance\":" + jsonNumber(unbalance, 2) + ",";
  json += "\"sensorsOK\":" + String(sensorsOK ? "true" : "false") + ",";
  json += "\"dolStartupActive\":" + String(dolStartupActive ? "true" : "false") + ",";
  json += "\"faultLatched\":" + String(faultLatched ? "true" : "false") + ",";
  json += "\"warningActive\":" + String(warningActive ? "true" : "false") + ",";
  json += "\"tempWarningActive\":" + String(tempWarningActive ? "true" : "false") + ",";
  json += "\"rotorTempWarningActive\":" + String(rotorTempWarningActive ? "true" : "false") + ",";
  json += "\"protectionState\":\"" + state + "\",";
  json += "\"systemMessage\":\"" + message + "\",";
  json += "\"faultReason\":\"" + String(faultReason) + "\"";
  json += "}";

  server.send(200, "application/json", json);
}

void startOfflineDashboard() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  server.on("/", HTTP_GET, handleDashboard);
  server.on("/data", HTTP_GET, handleDashboardData);
  server.begin();

  Serial.println("OFFLINE DASHBOARD STARTED");
  Serial.print("Wi-Fi: ");
  Serial.println(AP_SSID);
  Serial.print("Dashboard: http://");
  Serial.println(WiFi.softAPIP());
}

// =====================================================
// 30. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  startOfflineDashboard();

  analogReadResolution(12);

  // Current sensor ADC pins
  analogSetPinAttenuation(CURRENT_R, ADC_11db);
  analogSetPinAttenuation(CURRENT_Y, ADC_11db);
  analogSetPinAttenuation(CURRENT_B, ADC_11db);

  // Outputs
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(AUTO_START_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(RELAY_PIN, RELAY_OFF);
  digitalWrite(AUTO_START_PIN, RELAY_OFF);
  digitalWrite(BUZZER_PIN, LOW);

  // Voltage sensors
  sensorR.setSensitivity(VOLTAGE_SENSITIVITY_R);
  sensorY.setSensitivity(VOLTAGE_SENSITIVITY_Y);
  sensorB.setSensitivity(VOLTAGE_SENSITIVITY_B);

  // DS18B20 initialization
  statorSensor.begin();
  ambientSensor.begin();

  // 10-bit resolution: conversion takes about 187.5ms.
  statorSensor.setResolution(10);
  ambientSensor.setResolution(10);

  // Enable non-blocking temperature conversions.
  statorSensor.setWaitForConversion(false);
  ambientSensor.setWaitForConversion(false);

  // I2C LCD
  Wire.begin(SDA_PIN, SCL_PIN);

  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("3-PHASE MOTOR");

  lcd.setCursor(0, 1);
  lcd.print("INITIALIZING");

  Serial.println("MOTOR PROTECTION SYSTEM");
  Serial.println("ESP32 WROOM32");
  Serial.println("ACS712 20A - 100mV/A");
  Serial.println("RECOVERY DELAY - 3 SECONDS");
  Serial.println("VOLTAGE UNBALANCE LIMIT - 5.0 PERCENT");
  Serial.println("PHASE REVERSAL - NOT USED");

  Serial.print("STATOR DEVICES: ");
  Serial.println(statorSensor.getDeviceCount());

  Serial.print("AMBIENT DEVICES: ");
  Serial.println(ambientSensor.getDeviceCount());

  startupAt = millis();

  // Start the first temperature conversion.
  requestTemperatureConversion();
}

// =====================================================
// 31. MAIN LOOP
// =====================================================

void loop() {

  server.handleClient();

  // Read three current sensors
  currentR = cleanCurrent(readCurrent(CURRENT_R));
  currentY = cleanCurrent(readCurrent(CURRENT_Y));
  currentB = cleanCurrent(readCurrent(CURRENT_B));

  // Read three voltage sensors
  voltageR = cleanVoltage(sensorR.getRmsVoltage());
  voltageY = cleanVoltage(sensorY.getRmsVoltage());
  voltageB = cleanVoltage(sensorB.getRmsVoltage());

  // Objective 3: detect DOL starting-current transient.
  updateDOLStartDetection();

  // Update DS18B20 temperatures without long blocking delays
  updateTemperatures();

  // Update LPTN rotor temperature
  updateLPTN();

  // Calculate voltage unbalance
  calculateUnbalance();

  // Check temperature sensor availability
  checkTemperatureSensors();

  // Startup period
  if (!startupComplete &&
      millis() - startupAt >= STARTUP_TIME) {

    startupComplete = true;

    Serial.println("STARTUP COMPLETE");
  }

  // Protection checks
  if (!faultLatched && startupComplete) {

    if (detectPhaseLoss()) {

      tripSystem("PHASE LOSS");
    }

    else if (detectOverload()) {

      tripSystem("OVERCURRENT");
    }

    else if (sensorsOK && detectTemperatureFault()) {

      tripSystem("HIGH STATOR TEMP");
    }

    else if (sensorsOK && detectRotorTemperatureFault()) {

      tripSystem("HIGH ROTOR TEMP");
    }
  }

  // Normal operation or automatic recovery
  if (faultLatched) {

    digitalWrite(RELAY_PIN, RELAY_OFF);
    digitalWrite(AUTO_START_PIN, RELAY_OFF);

    automaticRecovery();
  }

  else if (startupComplete) {

    digitalWrite(RELAY_PIN, RELAY_ON);
  }

  else {

    digitalWrite(RELAY_PIN, RELAY_OFF);
  }

  // End automatic START pulse
  updateAutomaticStart();

  // Temperature and recovery warning buzzer
  updateBuzzer();

  // Temperature warning checks
  checkTemperatureWarning();

  // Update displays and serial readings
  displayReadings();
  printReadings();
}
