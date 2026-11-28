/*
 * ESP32 Energy Monitor (with Boot Auto-Calibration)
 */

#include "secrets.h"            // must come before the Blynk include (template defines)

#define BLYNK_PRINT Serial
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
#include <time.h>
#include <BlynkSimpleEsp32.h>
#include <ZMPT101B.h>
#include <ACS712.h>
#include <OneButton.h>
#include <UniversalTelegramBot.h>
#include <hd44780.h>
#include <hd44780ioClass/hd44780_I2Cexp.h>


// ============================================================================
//  CONFIGURATION - everything you may want to tweak is in this block
// ============================================================================

// ---- Pins (ADC1 only: ADC2 does not work while WiFi is on) ----
constexpr uint8_t PIN_VOLTAGE_SENSOR = 35;
constexpr uint8_t PIN_CURRENT_SENSOR = 34;
constexpr uint8_t PIN_RESET_BUTTON   = 4;      // button between this pin and GND

// ---- ADC ----
constexpr float    ADC_REFERENCE_VOLTS = 3.3f;
constexpr uint16_t ADC_MAX_COUNTS      = 4095; // 12-bit

// ---- Mains ----
constexpr float MAINS_FREQUENCY_HZ = 50.0f;

// ---- Auto-Calibration Reference Targets ----
constexpr bool  ENABLE_BOOT_AUTOCAL = true;
constexpr float CAL_REF_VOLTAGE_V   = 240.0f;  // Target voltage applied during 5s-15s window
constexpr float CAL_REF_CURRENT_A   = 0.8f;   // Target current applied during 5s-15s window

// ---- Voltage sensor (ZMPT101B @ 3.3V) ----
constexpr float DEFAULT_VOLTAGE_SENSITIVITY = 500.0f;
constexpr float VOLTAGE_NOISE_FLOOR_V       = 30.0f; // below this we treat mains as off

// ---- Current sensor (ACS712-30A @ 5V) ----
// Module sensitivity: 5A = 185, 20A = 100, 30A = 66 (mV per amp).
constexpr float ACS712_MV_PER_AMP     = 66.0f; // Changed to 66.0f for 30A version
// Set to 1.0f if no divider is used, or 0.5f if using two equal resistors.
constexpr float ACS712_DIVIDER_RATIO  = 1.0f;
constexpr float CURRENT_NOISE_FLOOR_A = 0.08f; // Slightly raised for 30A sensor noise floor

// ---- Energy and billing ----
constexpr float POWER_FACTOR = 1.0f;           // power = V x I x PF
constexpr float RATE_PER_KWH = 6.5f;           // currency units per kWh

// ---- Timing (Fixed multiplication syntax) ----
constexpr uint32_t MEASURE_INTERVAL_MS          = 1000;
constexpr uint32_t PAGE_ROTATE_INTERVAL_MS      = 3000;
constexpr uint32_t BLYNK_PUBLISH_INTERVAL_MS    = 2000;
constexpr uint32_t NVS_SAVE_INTERVAL_MS         = 5UL * 60 * 1000;   // 5 minutes
constexpr uint32_t TELEGRAM_REPORT_INTERVAL_MS  = 10UL * 1000;  // 10 Sec
constexpr uint32_t CONNECTION_CHECK_INTERVAL_MS = 5000;
constexpr uint32_t BLYNK_CONNECT_TIMEOUT_MS     = 3000;

// ---- LCD ----
constexpr uint8_t LCD_COLUMNS    = 16;
constexpr uint8_t LCD_ROWS       = 2;
constexpr uint8_t LCD_PAGE_COUNT = 2;

// ---- Button ----
constexpr unsigned int LONG_PRESS_MS = 3000;

// ---- Blynk virtual pins ----
constexpr uint8_t VPIN_VOLTAGE = V0;
constexpr uint8_t VPIN_CURRENT = V1;
constexpr uint8_t VPIN_POWER   = V2;
constexpr uint8_t VPIN_ENERGY  = V3;
constexpr uint8_t VPIN_COST    = V4;

// ---- Storage (ESP32 NVS) ----
constexpr char NVS_NAMESPACE[] = "energy";
constexpr char NVS_KEY_KWH[]   = "kwh";

// ---- Time ----
constexpr char   NTP_SERVER[]    = "pool.ntp.org";
constexpr time_t MIN_VALID_EPOCH = 24 * 3600;

// ---- Debug ----
constexpr bool LOG_READINGS_TO_SERIAL = true;


// ============================================================================
//  OBJECTS AND STATE
// ============================================================================

ZMPT101B voltageSensor(PIN_VOLTAGE_SENSOR, MAINS_FREQUENCY_HZ);
ACS712   currentSensor(PIN_CURRENT_SENSOR, ADC_REFERENCE_VOLTS, ADC_MAX_COUNTS,
                       ACS712_MV_PER_AMP * ACS712_DIVIDER_RATIO);

hd44780_I2Cexp lcd;
OneButton      resetButton;
Preferences    prefs;
BlynkTimer     timer;

WiFiClientSecure     telegramClient;
UniversalTelegramBot telegramBot(TELEGRAM_BOT_TOKEN, telegramClient);

struct Readings {
  float voltage = 0.0f;               // V RMS
  float current = 0.0f;               // A RMS
  float power   = 0.0f;               // W
};

Readings readings;
double   energyKWh          = 0.0;
uint32_t lastEnergyUpdateMs = 0;
uint8_t  lcdPage            = 0;
bool     clockSyncStarted   = false;

// Forward declaration for LCD helper
void lcdPrintf(uint8_t row, const char* format, ...);


// ============================================================================
//  SENSORS & AUTO-CALIBRATION
// ============================================================================

float readVoltageRms() {
  const float volts = voltageSensor.getRmsVoltage();
  return (volts < VOLTAGE_NOISE_FLOOR_V) ? 0.0f : volts;
}

float readCurrentRms() {
  const float amps = currentSensor.mA_AC(MAINS_FREQUENCY_HZ) / 1000.0f;
  return (amps < CURRENT_NOISE_FLOOR_A) ? 0.0f : amps;
}

void readSensors() {
  readings.voltage = readVoltageRms();
  readings.current = readCurrentRms();
  readings.power   = readings.voltage * readings.current * POWER_FACTOR;
}

void runBootCalibration() {
  const float defaultMvPerAmp = ACS712_MV_PER_AMP * ACS712_DIVIDER_RATIO;
  voltageSensor.setSensitivity(DEFAULT_VOLTAGE_SENSITIVITY);
  currentSensor.setmVperAmp(defaultMvPerAmp);

  // ---- PHASE 1: 0 to 5 Seconds (0V, 0A Zero-Load Calibration) ----
  Serial.println("[Cal] Phase 1: Keep Load OFF (0V, 0A) for 5 seconds...");
  for (int sec = 5; sec > 0; sec--) {
    lcdPrintf(0, "CAL 1: LOAD OFF ");
    lcdPrintf(1, "Zeroing in %ds...", sec);
    delay(1000);
  }

  // Sample and lock in the 0A DC midpoint (50Hz cycles)
  currentSensor.autoMidPoint(MAINS_FREQUENCY_HZ);
  currentSensor.suppressNoise(true); // Helps reduceESP32 ADC jitter on ACS712
  Serial.printf("[Cal] Midpoint locked at %d ADC counts\n", currentSensor.getMidPoint());

  // ---- PHASE 2: 5 to 15 Seconds (Apply 240V AC and 0.5A Load) ----
  Serial.println("[Cal] Phase 2: Turn ON 240V & 0.5A load now!");
  
  // Give the user 3 seconds to flip the switch and let inrush settle
  for (int sec = 3; sec > 0; sec--) {
    lcdPrintf(0, "TURN ON 240V/.5A");
    lcdPrintf(1, "Settling: %ds...", sec);
    delay(1000);
  }

  // Sample continuously over the remaining 7 seconds (total 10s window)
  float sumVoltage = 0.0f;
  float sumCurrent = 0.0f;
  int   samples    = 0;

  uint32_t startMs = millis();
  while (millis() - startMs < 7000) {
    int remainingSec = 7 - ((millis() - startMs) / 1000);
    lcdPrintf(0, "Calibrating...  ");
    lcdPrintf(1, "Wait %ds         ", remainingSec);

    float v = voltageSensor.getRmsVoltage();
    float i = currentSensor.mA_AC(MAINS_FREQUENCY_HZ) / 1000.0f;

    sumVoltage += v;
    sumCurrent += i;
    samples++;
    delay(200);
  }

  float avgRawV = (samples > 0) ? (sumVoltage / samples) : 0.0f;
  float avgRawI = (samples > 0) ? (sumCurrent / samples) : 0.0f;

  Serial.printf("[Cal] Raw Averages -> V: %.2f V, I: %.3f A\n", avgRawV, avgRawI);

  // ---- Calculate & Apply New Sensitivity Factors ----
  // 1. Voltage calibration: ZMPT101B getRmsVoltage() is inversely proportional to sensitivity
  //    Wait: In Abdurraziq Bachmid's library, getRmsVoltage() = (rawV / ADC_MAX) * VREF * sensitivity.
  //    Therefore: newSensitivity = oldSensitivity * (Target_V / Measured_V)
  if (avgRawV > 100.0f) { // Only calibrate if AC mains was actually turned on
    float newVoltSens = DEFAULT_VOLTAGE_SENSITIVITY * (CAL_REF_VOLTAGE_V / avgRawV);
    voltageSensor.setSensitivity(newVoltSens);
    Serial.printf("[Cal] Voltage Sensitivity updated: %.2f\n", newVoltSens);
  } else {
    Serial.println("[Cal] Voltage too low (<100V). Kept default sensitivity.");
  }

  // 2. Current calibration: In Rob Tillaart's ACS712 library, measured current is
  //    inversely proportional to mVperAmp: newMvPerAmp = oldMvPerAmp * (Measured_A / Target_A)
  if (avgRawI > 0.15f) { // Ensure load was actually detected
    float newMvPerAmp = defaultMvPerAmp * (avgRawI / CAL_REF_CURRENT_A);

    // Sanity check: keep within +/- 40% of nominal 66mV/A to prevent wild ADC noise errors
    if (newMvPerAmp > (defaultMvPerAmp * 0.6f) && newMvPerAmp < (defaultMvPerAmp * 1.4f)) {
      currentSensor.setmVperAmp(newMvPerAmp);
      Serial.printf("[Cal] Current mV/A updated: %.2f\n", newMvPerAmp);
    } else {
      Serial.printf("[Cal] Computed mV/A (%.2f) out of safe bounds. Kept default (%.2f).\n",
                    newMvPerAmp, defaultMvPerAmp);
    }
  } else {
    Serial.println("[Cal] Current too low (<0.15A). Kept default mV/A.");
  }

  lcdPrintf(0, "Calibration Done");
  lcdPrintf(1, "Starting Meter..");
  delay(1500);
}


// ============================================================================
//  ENERGY + STORAGE
// ============================================================================

void accumulateEnergy() {
  const uint32_t now       = millis();
  const uint32_t elapsedMs = now - lastEnergyUpdateMs;
  lastEnergyUpdateMs = now;

  // W x ms -> kWh  (1 kWh = 1000 W x 3,600,000 ms)
  energyKWh += static_cast<double>(readings.power) * elapsedMs / 3.6e9;
}

double currentCost() {
  return energyKWh * RATE_PER_KWH;
}

void loadEnergy() {
  prefs.begin(NVS_NAMESPACE, false);
  energyKWh = prefs.getDouble(NVS_KEY_KWH, 0.0);
  prefs.end();
}

void saveEnergy() {
  prefs.begin(NVS_NAMESPACE, false);
  prefs.putDouble(NVS_KEY_KWH, energyKWh);
  prefs.end();
}


// ============================================================================
//  LCD
// ============================================================================

void lcdPrintf(uint8_t row, const char* format, ...) {
  char text[LCD_COLUMNS + 1];
  va_list args;
  va_start(args, format);
  vsnprintf(text, sizeof(text), format, args);
  va_end(args);

  lcd.setCursor(0, row);
  lcd.print(text);
  for (size_t i = strlen(text); i < LCD_COLUMNS; i++) {
    lcd.print(' ');
  }
}

void updateLcd() {
  if (lcdPage == 0) {
    lcdPrintf(0, "V:%3.0fV I:%5.2fA", readings.voltage, readings.current);
    lcdPrintf(1, "Power:%7.1f W", readings.power);
  } else {
    lcdPrintf(0, "Energy:%5.2fkWh", energyKWh);
    lcdPrintf(1, "Cost: Rs %.2f", currentCost());
  }
}

void nextLcdPage() {
  lcdPage = (lcdPage + 1) % LCD_PAGE_COUNT;
  updateLcd();
}


// ============================================================================
//  CONNECTIVITY (Blynk + Telegram)
// ============================================================================

bool isClockSynced() {
  return time(nullptr) > MIN_VALID_EPOCH;
}

void maintainConnections() {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  if (!clockSyncStarted) {
    configTime(0, 0, NTP_SERVER);
    clockSyncStarted = true;
  }
  if (!Blynk.connected()) {
    Blynk.connect(BLYNK_CONNECT_TIMEOUT_MS);
  }
}

void publishToBlynk() {
  if (!Blynk.connected()) {
    return;
  }
  Blynk.virtualWrite(VPIN_VOLTAGE, readings.voltage);
  Blynk.virtualWrite(VPIN_CURRENT, readings.current);
  Blynk.virtualWrite(VPIN_POWER,   readings.power);
  Blynk.virtualWrite(VPIN_ENERGY,  static_cast<float>(energyKWh));
  Blynk.virtualWrite(VPIN_COST,    static_cast<float>(currentCost()));
}

void sendTelegramReport() {
  if (WiFi.status() != WL_CONNECTED || !isClockSynced()) {
    return;
  }

  char message[128];
  snprintf(message, sizeof(message),
           "Energy report\nEnergy: %.2f kWh\nCost: Rs %.2f\nPower now: %.0f W",
           energyKWh, currentCost(), readings.power);

  if (!telegramBot.sendMessage(TELEGRAM_CHAT_ID, message, "")) {
    Serial.println("[Telegram] send failed");
  }
}


// ============================================================================
//  TIMER CALLBACKS AND BUTTON ACTIONS
// ============================================================================

void measureAndDisplay() {
  readSensors();
  accumulateEnergy();
  updateLcd();

  if (LOG_READINGS_TO_SERIAL) {
    Serial.printf("V=%.1f V  I=%.3f A  P=%.1f W  E=%.4f kWh\n",
                  readings.voltage, readings.current, readings.power, energyKWh);
  }
}

void resetEnergyCounter() {
  energyKWh = 0.0;
  saveEnergy();
  lcdPrintf(0, "Energy counter");
  lcdPrintf(1, "reset");
  Serial.println("[Energy] counter reset");
}


// ============================================================================
//  SETUP / LOOP
// ============================================================================

void setupLcd() {
  const int status = lcd.begin(LCD_COLUMNS, LCD_ROWS);
  if (status) {
    Serial.printf("[LCD] init failed, status %d\n", status);
    return;
  }
  lcd.backlight();
  lcdPrintf(0, "Energy Monitor");
  lcdPrintf(1, "Starting...");
}

void setupSensors() {
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);        // full 0-3.3 V input range

  if (ENABLE_BOOT_AUTOCAL) {
    runBootCalibration();
  } else {
    voltageSensor.setSensitivity(DEFAULT_VOLTAGE_SENSITIVITY);
    currentSensor.autoMidPoint(MAINS_FREQUENCY_HZ);
  }
}

void setupButton() {
  resetButton.setup(PIN_RESET_BUTTON, INPUT_PULLUP, true);   // active LOW
  resetButton.setPressMs(LONG_PRESS_MS);
  resetButton.attachClick(nextLcdPage);
  resetButton.attachLongPressStart(resetEnergyCounter);
}

void setupConnectivity() {
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Blynk.config(BLYNK_AUTH_TOKEN);
  telegramClient.setCACert(TELEGRAM_CERTIFICATE_ROOT);
}

void setupTimers() {
  timer.setInterval(MEASURE_INTERVAL_MS,          measureAndDisplay);
  timer.setInterval(PAGE_ROTATE_INTERVAL_MS,      nextLcdPage);
  timer.setInterval(BLYNK_PUBLISH_INTERVAL_MS,    publishToBlynk);
  timer.setInterval(NVS_SAVE_INTERVAL_MS,         saveEnergy);
  timer.setInterval(TELEGRAM_REPORT_INTERVAL_MS,  sendTelegramReport);
  timer.setInterval(CONNECTION_CHECK_INTERVAL_MS, maintainConnections);
}

void setup() {
  Serial.begin(115200);

  setupLcd();
  setupSensors();
  setupButton();
  loadEnergy();
  setupConnectivity();
  setupTimers();

  lastEnergyUpdateMs = millis();
}

void loop() {
  if (Blynk.connected()) {
    Blynk.run();
  }
  timer.run();
  resetButton.tick();
}