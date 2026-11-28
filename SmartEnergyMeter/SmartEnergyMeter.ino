


// 1. Fill in your credentials from Blynk.Console
#define BLYNK_TEMPLATE_ID ""
#define BLYNK_TEMPLATE_NAME ""
#define BLYNK_AUTH_TOKEN ""

#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>

char ssid[] = "";
char pass[] = "";

// Set to true for standard Active-LOW relay boards, or false for Active-HIGH (LEDs/SSRs)
const bool ACTIVE_LOW = false;

// 18 safe Output GPIOs on ESP32 DevKit V1 mapped to Virtual Pins V0 - V17
// Index 0 = V0, Index 1 = V1, ..., Index 17 = V17
const int gpioPins[] = {
  4,   // V0  - Safe
  13,  // V1  - Safe
  16,  // V2  - Safe (RX2)
  17,  // V3  - Safe (TX2)
  18,  // V4  - Safe
  19,  // V5  - Safe
  21,  // V6  - Safe (SDA)
  22,  // V7  - Safe (SCL)
  23,  // V8  - Safe
  25,  // V9  - Safe
  26,  // V10 - Safe
  27,  // V11 - Safe
  32,  // V12 - Safe
  33,  // V13 - Safe
  //2,   // V14 - On-board LED (must not be pulled HIGH externally at boot)
  //5,   // V15 - Strapping pin (brief PWM pulse at boot)
  //14,  // V16 - Brief HIGH pulse at boot
  //15   // V17 - Strapping pin (brief PWM pulse at boot)
  // Optional: Add 0 (V18) and 12 (V19) here ONLY if external loads do not pull GPIO 0 LOW or GPIO 12 HIGH at boot
};

const int NUM_GPIOS = sizeof(gpioPins) / sizeof(gpioPins[0]);

void writePinState(int pin, int blynkValue) {
  bool turnOn = (blynkValue == 1);
  if (ACTIVE_LOW) {
    digitalWrite(pin, turnOn ? LOW : HIGH);
  } else {
    digitalWrite(pin, turnOn ? HIGH : LOW);
  }
}

// Synchronize all Virtual Pin states from Blynk cloud upon connection/reconnection
BLYNK_CONNECTED() {
  Blynk.syncAll();
}

// Automatically handles V0 through V17 without needing 18 separate functions
BLYNK_WRITE_DEFAULT() {
  int vPin = request.pin;
  int value = param.asInt();

  if (vPin >= 0 && vPin < NUM_GPIOS) {
    int targetGpio = gpioPins[vPin];
    writePinState(targetGpio, value);

    Serial.print("Virtual Pin V");
    Serial.print(vPin);
    Serial.print(" -> GPIO ");
    Serial.print(targetGpio);
    Serial.print(" set to: ");
    Serial.println(value ? "ON" : "OFF");
  }
}

void setup() {
  Serial.begin(115200);

  // Initialize all mapped GPIOs as outputs in the OFF state
  for (int i = 0; i < NUM_GPIOS; i++) {
    pinMode(gpioPins[i], OUTPUT);
    writePinState(gpioPins[i], 0);
  }

  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);
}

void loop() {
  Blynk.run();
}