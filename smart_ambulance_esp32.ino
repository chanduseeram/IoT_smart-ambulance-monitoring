/*
  Smart Ambulance: Real-time Patient Monitoring
  ESP32 + LM35 (Temperature) + MAX30102 (Heart Rate & SpO2) + NEO-6M (GPS)
  Sends live data to Blynk Cloud + local buzzer/LED alerts

  Libraries needed (Install via Arduino IDE Library Manager):
  - Blynk (by Volodymyr Shymanskyy)
  - MAX30105lib (by SparkFun) -- works for MAX30102 too
  - TinyGPSPlus (by Mikal Hart)
  - WiFi (built-in for ESP32)

  Wiring:
  LM35        -> OUT to GPIO34 (ADC)
  MAX30102    -> SDA to GPIO21, SCL to GPIO22 (I2C)
  NEO-6M GPS  -> TX to GPIO16 (RX2), RX to GPIO17 (TX2)
  Buzzer      -> GPIO25
  LED (Red)   -> GPIO26
  LED (Green) -> GPIO27
*/

#define BLYNK_TEMPLATE_ID   "YourTemplateID"      // From Blynk.Console
#define BLYNK_TEMPLATE_NAME "Smart Ambulance"
#define BLYNK_AUTH_TOKEN    "YourAuthToken"        // From Blynk.Console

#include <WiFi.h>
#include <WiFiClient.h>
#include <BlynkSimpleEsp32.h>
#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

// ---------- WiFi Credentials ----------
char ssid[] = "YourWiFiSSID";
char pass[] = "YourWiFiPassword";

// ---------- Pin Definitions ----------
#define LM35_PIN     34
#define BUZZER_PIN   25
#define LED_RED      26
#define LED_GREEN    27

// ---------- Blynk Virtual Pins ----------
#define VPIN_TEMP     V0
#define VPIN_HR       V1
#define VPIN_SPO2     V2
#define VPIN_GPS_MAP  V3   // Blynk Map widget
#define VPIN_ALERT    V4   // Blynk Terminal/Notification

// ---------- Threshold values (tweak as needed) ----------
const float TEMP_HIGH   = 38.0;   // °C
const float TEMP_LOW    = 35.0;
const int   HR_HIGH     = 120;    // bpm
const int   HR_LOW      = 50;
const int   SPO2_LOW    = 90;     // %

// ---------- Sensor Objects ----------
MAX30105 particleSensor;
TinyGPSPlus gps;
HardwareSerial gpsSerial(2); // UART2 -> RX2=16, TX2=17

// ---------- Heart rate calc vars ----------
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
float beatsPerMinute;
int beatAvg;

// Very simplified SpO2 estimate placeholder (for real SpO2 use MAX30105's
// built-in algorithm from SparkFun's "spo2_algorithm.h" example)
int spo2Value = 98;

BlynkTimer timer;

void setup() {
  Serial.begin(115200);
  gpsSerial.begin(9600, SERIAL_8N1, 16, 17);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_RED, LOW);
  digitalWrite(LED_GREEN, HIGH);

  // Init MAX30102
  Wire.begin(21, 22);
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found. Check wiring.");
  } else {
    particleSensor.setup();
    particleSensor.setPulseAmplitudeRed(0x0A);
    particleSensor.setPulseAmplitudeGreen(0);
  }

  // Connect WiFi + Blynk
  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  // Schedule periodic sensor read + upload every 2 seconds
  timer.setInterval(2000L, readAndSendData);
}

void loop() {
  Blynk.run();
  timer.run();
  readGPS();     // GPS needs continuous feeding
  readHeartRate(); // Heart rate needs continuous sampling
}

// ---------------- GPS ----------------
void readGPS() {
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }
}

// ---------------- Heart Rate (MAX30102) ----------------
void readHeartRate() {
  long irValue = particleSensor.getIR();

  if (checkForBeat(irValue)) {
    long delta = millis() - lastBeat;
    lastBeat = millis();

    beatsPerMinute = 60 / (delta / 1000.0);

    if (beatsPerMinute < 255 && beatsPerMinute > 20) {
      rates[rateSpot++] = (byte)beatsPerMinute;
      rateSpot %= RATE_SIZE;

      beatAvg = 0;
      for (byte x = 0; x < RATE_SIZE; x++) beatAvg += rates[x];
      beatAvg /= RATE_SIZE;
    }
  }
}

// ---------------- Temperature ----------------
float readTemperature() {
  int adcValue = analogRead(LM35_PIN);
  // ESP32 ADC: 12-bit (0-4095), reference ~3.3V
  float voltage = adcValue * (3.3 / 4095.0);
  float temperatureC = voltage * 100.0; // LM35: 10mV per °C
  return temperatureC;
}

// ---------------- Master read + upload ----------------
void readAndSendData() {
  float temperature = readTemperature();
  int heartRate = beatAvg;
  int spo2 = spo2Value; // Replace with real algorithm if needed

  Serial.printf("Temp: %.2f C | HR: %d bpm | SpO2: %d%%\n",
                temperature, heartRate, spo2);

  // Send to Blynk
  Blynk.virtualWrite(VPIN_TEMP, temperature);
  Blynk.virtualWrite(VPIN_HR, heartRate);
  Blynk.virtualWrite(VPIN_SPO2, spo2);

  if (gps.location.isValid()) {
    float lat = gps.location.lat();
    float lng = gps.location.lng();
    Blynk.virtualWrite(VPIN_GPS_MAP, 1, lat, lng, "Ambulance");
    Serial.printf("GPS: %.6f, %.6f\n", lat, lng);
  } else {
    Serial.println("GPS: waiting for fix...");
  }

  checkAlerts(temperature, heartRate, spo2);
}

// ---------------- Alert Logic ----------------
void checkAlerts(float temperature, int heartRate, int spo2) {
  bool critical = false;
  String message = "";

  if (temperature > TEMP_HIGH || temperature < TEMP_LOW) {
    critical = true;
    message += "Temp abnormal! ";
  }
  if (heartRate > HR_HIGH || (heartRate < HR_LOW && heartRate != 0)) {
    critical = true;
    message += "HR abnormal! ";
  }
  if (spo2 < SPO2_LOW) {
    critical = true;
    message += "Low SpO2! ";
  }

  if (critical) {
    digitalWrite(BUZZER_PIN, HIGH);
    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_GREEN, LOW);
    Blynk.virtualWrite(VPIN_ALERT, message);
    Blynk.logEvent("critical_alert", message); // Requires event set up in Blynk.Console
    Serial.println("ALERT: " + message);
  } else {
    digitalWrite(BUZZER_PIN, LOW);
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_GREEN, HIGH);
  }
}
