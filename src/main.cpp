#define BLYNK_TEMPLATE_ID "YOUR_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "YOUR_TEMPLATE_NAME"
#define BLYNK_AUTH_TOKEN "YOUR_AUTH_TOKEN"
#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <BlynkSimpleEsp32.h>
#include <DHT.h>
#include <TinyGPS++.h>

/*
 * Configuration
 */

const char *SSID_NAME = "YOUR_WIFI_NAME";
const char *SSID_PASSWORD = "YOUR_WIFI_PASSWORD";
const char *ALERT_PHONE_NUMBERS[] = {
    "+639xxxxxxxxx",
    "+639yyyyyyyyy",
};
const size_t ALERT_PHONE_COUNT = sizeof(ALERT_PHONE_NUMBERS) / sizeof(ALERT_PHONE_NUMBERS[0]);

const char *RESEND_API_KEY = "YOUR_RESEND_API_KEY";
const char *RESEND_URL = "https://api.resend.com/emails";
const char *RESEND_FROM = "Sender <onboarding@resend.dev>";
const char *ALERT_EMAIL_ADDRESSES[] = {
    "user1@example.com",
    "user2@example.com",
};
const size_t ALERT_EMAIL_COUNT = sizeof(ALERT_EMAIL_ADDRESSES) / sizeof(ALERT_EMAIL_ADDRESSES[0]);

const int GAS_ON_THRESHOLD = 500;
const int GAS_OFF_THRESHOLD = 400;
const float TEMP_ON_THRESHOLD = 60.0f;
const float TEMP_OFF_THRESHOLD = 55.0f;

enum AlarmState : uint8_t
{
  STATE_NORMAL = 0,
  STATE_LOW = 1,
  STATE_MEDIUM = 2,
  STATE_HIGH = 3
};

// Blynk virtual pins
#define VPIN_TEMPERATURE V0
#define VPIN_HUMIDITY V1
#define VPIN_GAS_VALUE V2
#define VPIN_FLAME V3
#define VPIN_GAS V4
#define VPIN_ALERT_LEVEL V5

/*
 * Pin assignments
 */

const uint8_t FLAME_1 = 25;
const uint8_t FLAME_2 = 26;
const uint8_t FLAME_3 = 27;
const uint8_t FLAME_4 = 32;

const uint8_t DHT_PIN = 33;
#define DHT_TYPE DHT11

const uint8_t MQ6_AO = 34;

const uint8_t LED_RED = 18;
const uint8_t LED_YELLOW = 19;
const uint8_t LED_GREEN = 21;
const uint8_t BUZZER_PIN = 22;

// ESP32 30-pin DevKit UART mapping:
// GPS   (NEO-6M): TX -> GPIO13 (ESP RX1), RX -> GPIO14 (ESP TX1)
// SIM800L v2:     TX -> GPIO16 (ESP RX2), RX -> GPIO17 (ESP TX2)
const uint8_t GPS_RX_PIN = 13;
const uint8_t GPS_TX_PIN = 14;
const uint8_t SIM800_RX_PIN = 16;
const uint8_t SIM800_TX_PIN = 17;
const uint32_t GPS_BAUD = 9600;
const uint32_t SIM800_BAUD = 9600;

/*
 * Globals
 */

DHT dht(DHT_PIN, DHT_TYPE);
BlynkTimer blynkTimer;
TinyGPSPlus gps;
HardwareSerial gpsSerial(1);
HardwareSerial sim800Serial(2);

int flameDetected = 0;
int gasDetected = 0;
int tempDetected = 0;
int gasSensorValue = 0;
float temperature = NAN;
float humidity = NAN;

int flameCounter = 0;
const int FLAME_ON_THRESHOLD = 3;
const int FLAME_OFF_THRESHOLD = 10;

AlarmState currentState = STATE_NORMAL;
AlarmState buzzerState = STATE_NORMAL;
volatile AlarmState pendingAlertState = STATE_NORMAL;
volatile bool smsBusy = false;
bool sim800Ready = false;
unsigned long lastSmsMs = 0;
SemaphoreHandle_t smsSemaphore = nullptr;
bool buzzerHoldActive = false;
unsigned long buzzerHoldUntilMs = 0;

double lastValidLat = 0.0;
double lastValidLng = 0.0;
bool gpsHasFix = false;
unsigned long lastGpsDebugMs = 0;
const unsigned long GPS_DEBUG_INTERVAL_MS = 10000;

unsigned long lastDhtReadMs = 0;
const unsigned long DHT_INTERVAL_MS = 3000;
const uint8_t DHT_READ_RETRIES = 3;
uint8_t dhtFailCount = 0;

unsigned long lastBuzzerToggleMs = 0;
bool buzzerOn = false;
const unsigned long GAS_BEEP_INTERVAL_MS = 1000;    // gas alert: beep every 1 second
const unsigned long TEMP_BEEP_INTERVAL_MS = 3000;   // temp alert: beep every 3 seconds
const unsigned long ALERT_BEEP_ON_MS = 200;         // buzzer ON pulse length
const unsigned long BUZZER_HOLD_MS = 10000;         // hold buzzer pattern for 10 seconds
const unsigned long SMS_REPEAT_INTERVAL_MS = 60000; // repeat SMS every 60 seconds while alarm active

/*
 * Function declarations
 */

void readSensors();
void updateDHT();
void updateGPS();
AlarmState computeAlarmState();
void onStateChanged(AlarmState newState);
void updateBuzzerHold(unsigned long now);
void primeBuzzerForState(AlarmState state, unsigned long now);
void applyBuzzerForState(AlarmState state, unsigned long now);
void applyOutputs(AlarmState state);
void updatePeriodicBuzzer(unsigned long now, unsigned long intervalMs);
void initGpsUart();
bool waitForSim800(const char *expected, uint32_t timeoutMs, const char *altExpected = nullptr);
bool sendSim800Command(const char *command, const char *expected, uint32_t timeoutMs);
bool initSim800();
const char *alarmStateLabel(AlarmState state);
String buildLocationText();
bool sendSMS(const String &phone, const String &message);
void queueAlertSms(AlarmState state);
void smsTask(void *param);
void sendToBlynk();
void setLEDs(bool red, bool yellow, bool green);
bool sendAlertEmail(const String &subject, const String &body);

void setup()
{
  Serial.begin(115200);
  delay(100);

  analogReadResolution(10);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);

  pinMode(FLAME_1, INPUT_PULLUP);
  pinMode(FLAME_2, INPUT_PULLUP);
  pinMode(FLAME_3, INPUT_PULLUP);
  pinMode(FLAME_4, INPUT_PULLUP);

  dht.begin();
  delay(1000); // DHT11 startup settle time

  initGpsUart();
  sim800Ready = initSim800();

  smsSemaphore = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(smsTask, "smsTask", 4096, nullptr, 1, nullptr, 0);

  WiFi.mode(WIFI_STA);
  WiFi.begin(SSID_NAME, SSID_PASSWORD);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 30)
  {
    setLEDs(true, true, true);
    delay(250);
    setLEDs(false, false, false);
    delay(250);
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED)
  {
    Blynk.config(BLYNK_AUTH_TOKEN);
    Blynk.connect(5000);
    blynkTimer.setInterval(2000L, sendToBlynk);
  }

  setLEDs(true, true, true);
  buzzerOn = true;
  digitalWrite(BUZZER_PIN, HIGH);
  delay(1500);
  setLEDs(false, false, true);
  buzzerOn = false;
  digitalWrite(BUZZER_PIN, LOW);
}

void loop()
{
  updateGPS();

  if (WiFi.status() == WL_CONNECTED)
  {
    Blynk.run();
    blynkTimer.run();
  }

  readSensors();

  AlarmState newState = computeAlarmState();
  if (newState != currentState)
  {
    onStateChanged(newState);
  }

  // Repeat SMS every 60s while alarm is active.
  if (currentState != STATE_NORMAL && !smsBusy &&
      (millis() - lastSmsMs >= SMS_REPEAT_INTERVAL_MS))
  {
    queueAlertSms(currentState);
  }

  updateBuzzerHold(millis());
  applyOutputs(currentState);

  delay(10);
}

void readSensors()
{
  bool flameRaw = (digitalRead(FLAME_1) == LOW) ||
                  (digitalRead(FLAME_2) == LOW) ||
                  (digitalRead(FLAME_3) == LOW) ||
                  (digitalRead(FLAME_4) == LOW);

  if (flameRaw)
  {
    flameCounter = min(flameCounter + 1, FLAME_ON_THRESHOLD);
  }
  else
  {
    flameCounter = max(flameCounter - 1, -FLAME_OFF_THRESHOLD);
  }

  if (flameCounter >= FLAME_ON_THRESHOLD)
    flameDetected = 1;
  else if (flameCounter <= -FLAME_OFF_THRESHOLD)
    flameDetected = 0;

  gasSensorValue = analogRead(MQ6_AO);
  if (gasSensorValue >= GAS_ON_THRESHOLD)
    gasDetected = 1;
  else if (gasSensorValue <= GAS_OFF_THRESHOLD)
    gasDetected = 0;

  updateDHT();
}

void updateDHT()
{
  unsigned long now = millis();
  if (now - lastDhtReadMs < DHT_INTERVAL_MS)
    return;

  lastDhtReadMs = now;

  float t = NAN;
  float h = NAN;

  for (uint8_t i = 0; i < DHT_READ_RETRIES; i++)
  {
    t = dht.readTemperature();
    h = dht.readHumidity();

    if (!isnan(t) && !isnan(h))
      break;

    delay(60);
  }

  bool validT = !isnan(t);
  bool validH = !isnan(h);

  if (validT)
  {
    temperature = t;
    if (temperature >= TEMP_ON_THRESHOLD)
      tempDetected = 1;
    else if (temperature <= TEMP_OFF_THRESHOLD)
      tempDetected = 0;
  }
  if (validH)
    humidity = h;

  if (!validT && !validH)
  {
    dhtFailCount++;
    Serial.println("[DHT] Read failed.");

    // Reinitialize after repeated failures.
    if (dhtFailCount >= 5)
    {
      Serial.println("[DHT] Reinitializing sensor...");
      dht.begin();
      dhtFailCount = 0;
    }
  }
  else
  {
    dhtFailCount = 0;
  }
}

AlarmState computeAlarmState()
{
  bool flameActive = (flameDetected == 1);
  bool gasActive = (gasDetected == 1);
  bool tempActive = (tempDetected == 1);
  bool allSensorsActive = (flameActive && gasActive && tempActive);

  if (flameActive || allSensorsActive)
    return STATE_HIGH;

  // Gas and temperature both active — elevated risk.
  if (gasActive && tempActive)
    return STATE_HIGH;

  // Gas-only condition.
  if (gasActive)
    return STATE_MEDIUM;

  // Temperature-only condition.
  if (tempActive)
    return STATE_LOW;

  return STATE_NORMAL;
}

void onStateChanged(AlarmState newState)
{
  AlarmState previousState = currentState;
  currentState = newState;

  unsigned long now = millis();

  if (newState != STATE_NORMAL)
  {
    queueAlertSms(newState);
  }

  // Push sensor data to Blynk immediately on state change.
  sendToBlynk();

  if (previousState != STATE_NORMAL && newState == STATE_NORMAL)
  {
    buzzerState = previousState;
    buzzerHoldActive = true;
    buzzerHoldUntilMs = now + BUZZER_HOLD_MS;
    primeBuzzerForState(buzzerState, now);
    return;
  }

  buzzerHoldActive = false;
  buzzerState = newState;
  primeBuzzerForState(buzzerState, now);
}

void updatePeriodicBuzzer(unsigned long now, unsigned long intervalMs)
{
  if (buzzerOn)
  {
    if (now - lastBuzzerToggleMs >= ALERT_BEEP_ON_MS)
    {
      buzzerOn = false;
      digitalWrite(BUZZER_PIN, LOW);
      lastBuzzerToggleMs = now;
    }
  }
  else
  {
    if (now - lastBuzzerToggleMs >= intervalMs)
    {
      buzzerOn = true;
      digitalWrite(BUZZER_PIN, HIGH);
      lastBuzzerToggleMs = now;
    }
  }
}

void applyOutputs(AlarmState state)
{
  unsigned long now = millis();

  // Use buzzerState for LEDs so they match the buzzer during holdover.
  AlarmState ledState = buzzerHoldActive ? buzzerState : state;

  switch (ledState)
  {
  case STATE_HIGH:
    setLEDs(true, false, false);
    break;

  case STATE_MEDIUM:
    setLEDs(false, true, false);
    break;

  case STATE_LOW:
    setLEDs(false, true, true);
    break;

  case STATE_NORMAL:
  default:
    setLEDs(false, false, true);
    break;
  }

  applyBuzzerForState(buzzerState, now);
}

void updateBuzzerHold(unsigned long now)
{
  if (!buzzerHoldActive)
    return;

  if ((long)(now - buzzerHoldUntilMs) >= 0)
  {
    buzzerHoldActive = false;
    buzzerState = currentState;
    primeBuzzerForState(buzzerState, now);
  }
}

void primeBuzzerForState(AlarmState state, unsigned long now)
{
  lastBuzzerToggleMs = now;

  if (state == STATE_HIGH)
  {
    buzzerOn = true;
    digitalWrite(BUZZER_PIN, HIGH);
    return;
  }

  if (state == STATE_LOW || state == STATE_MEDIUM)
  {
    buzzerOn = false;
    digitalWrite(BUZZER_PIN, LOW);

    // Start periodic beep immediately per-state interval.
    if (state == STATE_MEDIUM)
      lastBuzzerToggleMs = now - GAS_BEEP_INTERVAL_MS;
    else
      lastBuzzerToggleMs = now - TEMP_BEEP_INTERVAL_MS;
    return;
  }

  buzzerOn = false;
  digitalWrite(BUZZER_PIN, LOW);
}

void applyBuzzerForState(AlarmState state, unsigned long now)
{
  if (state == STATE_HIGH)
  {
    buzzerOn = true;
    digitalWrite(BUZZER_PIN, HIGH);
    return;
  }

  if (state == STATE_LOW || state == STATE_MEDIUM)
  {
    if (state == STATE_MEDIUM)
      updatePeriodicBuzzer(now, GAS_BEEP_INTERVAL_MS);
    else
      updatePeriodicBuzzer(now, TEMP_BEEP_INTERVAL_MS);
    return;
  }

  buzzerOn = false;
  digitalWrite(BUZZER_PIN, LOW);
}

void initGpsUart()
{
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("[GPS] UART ready.");
}

void updateGPS()
{
  while (gpsSerial.available() > 0)
  {
    char c = (char)gpsSerial.read();
    gps.encode(c);

    // Dump raw NMEA to Serial for first 30 seconds to diagnose wiring.
    if (millis() < 30000)
      Serial.print(c);
  }

  // Cache last known good coordinates whenever we have a valid fix.
  if (gps.location.isValid() && gps.location.age() < 15000)
  {
    lastValidLat = gps.location.lat();
    lastValidLng = gps.location.lng();
    gpsHasFix = true;
  }

  // Periodic debug output.
  unsigned long now = millis();
  if (now - lastGpsDebugMs >= GPS_DEBUG_INTERVAL_MS)
  {
    lastGpsDebugMs = now;
    Serial.printf("[GPS] chars=%lu sats=%d valid=%d age=%lums fix=%s",
                  gps.charsProcessed(), gps.satellites.value(),
                  gps.location.isValid(), gps.location.age(),
                  gpsHasFix ? "YES" : "NO");
    if (gpsHasFix)
      Serial.printf(" lat=%.6f lng=%.6f", lastValidLat, lastValidLng);
    Serial.println();

    if (gps.charsProcessed() < 10)
      Serial.println("[GPS] WARNING: No data received. Check wiring: GPS TX -> ESP32 GPIO13, or try swapping RX/TX wires.");
  }
}

bool waitForSim800(const char *expected, uint32_t timeoutMs, const char *altExpected)
{
  String response;
  unsigned long start = millis();

  while (millis() - start < timeoutMs)
  {
    while (sim800Serial.available() > 0)
    {
      char c = (char)sim800Serial.read();
      response += c;

      if (response.indexOf(expected) >= 0)
        return true;
      if (altExpected != nullptr && response.indexOf(altExpected) >= 0)
        return true;
      if (response.indexOf("ERROR") >= 0)
        return false;
    }
    delay(10);
  }

  return false;
}

bool sendSim800Command(const char *command, const char *expected, uint32_t timeoutMs)
{
  while (sim800Serial.available() > 0)
    sim800Serial.read();

  sim800Serial.print(command);
  sim800Serial.print("\r");
  return waitForSim800(expected, timeoutMs, nullptr);
}

bool initSim800()
{
  sim800Serial.begin(SIM800_BAUD, SERIAL_8N1, SIM800_RX_PIN, SIM800_TX_PIN);
  delay(500);

  for (uint8_t i = 0; i < 5; i++)
  {
    if (sendSim800Command("AT", "OK", 2000))
    {
      sendSim800Command("ATE0", "OK", 1000);
      if (sendSim800Command("AT+CMGF=1", "OK", 2000))
      {
        Serial.println("[SIM800] Ready.");
        return true;
      }
    }
    delay(500);
  }

  Serial.println("[SIM800] Init failed.");
  return false;
}

const char *alarmStateLabel(AlarmState state)
{
  switch (state)
  {
  case STATE_LOW:
    return "LOW";
  case STATE_MEDIUM:
    return "MEDIUM";
  case STATE_HIGH:
    return "HIGH";
  case STATE_NORMAL:
  default:
    return "NORMAL";
  }
}

String buildLocationText()
{
  // Use live fix if fresh enough, otherwise fall back to last known.
  if (gps.location.isValid() && gps.location.age() < 15000)
  {
    String lat = String(gps.location.lat(), 6);
    String lng = String(gps.location.lng(), 6);
    return "Location: https://maps.google.com/?q=" + lat + "," + lng;
  }

  if (gpsHasFix)
  {
    String lat = String(lastValidLat, 6);
    String lng = String(lastValidLng, 6);
    return "Last Known Location: https://maps.google.com/?q=" + lat + "," + lng;
  }

  return "Location: GPS fix unavailable";
}

bool sendSMS(const String &phone, const String &message)
{
  if (!sim800Ready)
  {
    sim800Ready = initSim800();
    if (!sim800Ready)
      return false;
  }

  if (!sendSim800Command("AT+CMGF=1", "OK", 2000))
    return false;

  while (sim800Serial.available() > 0)
    sim800Serial.read();

  sim800Serial.print("AT+CMGS=\"");
  sim800Serial.print(phone);
  sim800Serial.print("\"\r");

  if (!waitForSim800(">", 4000, nullptr))
    return false;

  sim800Serial.print(message);
  sim800Serial.write(26); // CTRL+Z

  return waitForSim800("+CMGS:", 15000, "OK");
}

struct EmailTaskParams
{
  String subject;
  String body;
};

void emailTask(void *param)
{
  EmailTaskParams *p = (EmailTaskParams *)param;
  sendAlertEmail(p->subject, p->body);
  delete p;
  vTaskDelete(nullptr);
}

void queueAlertSms(AlarmState state)
{
  if (smsBusy)
    return;

  pendingAlertState = state;
  smsBusy = true;
  lastSmsMs = millis();
  xSemaphoreGive(smsSemaphore);
}

void smsTask(void *param)
{
  (void)param;

  for (;;)
  {
    xSemaphoreTake(smsSemaphore, portMAX_DELAY);

    const char *level = alarmStateLabel(pendingAlertState);
    String location = buildLocationText();

    // --- State-specific content for BFP dispatch ---
    String sms;
    String emailSubject;
    String emailBody;

    if (pendingAlertState == STATE_HIGH)
    {
      // SMS - HIGH: Active fire, requesting dispatch
      sms = "FIRECON DISPATCH - ALARM: HIGH\n";
      sms += "Active fire or imminent fire threat detected.\n";
      sms += "Flame: ";
      sms += (flameDetected == 1) ? "DETECTED" : "Negative";
      sms += " | Gas: ";
      sms += (gasDetected == 1) ? "DETECTED" : "Negative";
      sms += " (";
      sms += String(gasSensorValue);
      sms += ")";
      if (!isnan(temperature))
      {
        sms += " | Temp: ";
        sms += String(temperature, 1);
        sms += "C";
      }
      sms += "\n";
      sms += location;
      sms += "\nRequesting immediate dispatch of fire suppression units.";

      // Email - HIGH
      emailSubject = "[FIRECON] DISPATCH REQUEST - Active Fire Detected";
      emailBody = "FIRECON AUTOMATED DISPATCH REQUEST\n";
      emailBody += "===================================\n\n";
      emailBody += "ALARM LEVEL: HIGH\n";
      emailBody += "INCIDENT TYPE: Active fire / Imminent fire threat\n\n";
      emailBody += "The Firecon detection system has triggered a high-level alarm. On-site sensors have confirmed the presence of flames and/or a combination of hazardous gas concentrations and critically elevated temperatures consistent with an active or developing structural fire.\n\n";
      emailBody += "Immediate response and dispatch of fire suppression units is requested.\n\n";
    }
    else if (pendingAlertState == STATE_MEDIUM)
    {
      // SMS - MEDIUM: Gas leak, pre-fire condition
      sms = "FIRECON ALERT - ALARM: MEDIUM\n";
      sms += "Combustible gas leak detected. Pre-fire condition.\n";
      sms += "Gas: DETECTED (";
      sms += String(gasSensorValue);
      sms += ") | Flame: ";
      sms += (flameDetected == 1) ? "DETECTED" : "Negative";
      if (!isnan(temperature))
      {
        sms += " | Temp: ";
        sms += String(temperature, 1);
        sms += "C";
      }
      sms += "\n";
      sms += location;
      sms += "\nRisk of ignition or explosion. Standby or dispatch recommended.";

      // Email - MEDIUM
      emailSubject = "[FIRECON] PRE-FIRE ALERT - Gas Leak Detected";
      emailBody = "FIRECON AUTOMATED ALERT\n";
      emailBody += "========================\n\n";
      emailBody += "ALARM LEVEL: MEDIUM\n";
      emailBody += "INCIDENT TYPE: Combustible gas leak (Pre-fire condition)\n\n";
      emailBody += "The Firecon detection system has identified elevated combustible gas concentrations at the monitored site. No open flames have been detected at this time, however the gas levels present a significant risk of ignition or explosion.\n\n";
      emailBody += "This is classified as a pre-fire condition. Dispatch of a response unit for on-site assessment is recommended. If conditions escalate, a follow-up high-level dispatch request will be issued automatically.\n\n";
    }
    else
    {
      // SMS - LOW: Abnormal temperature, advisory
      sms = "FIRECON ADVISORY - ALARM: LOW\n";
      sms += "Abnormal temperature rise detected.\n";
      sms += "Temp: ";
      sms += !isnan(temperature) ? String(temperature, 1) + "C" : "N/A";
      sms += " | Flame: ";
      sms += (flameDetected == 1) ? "DETECTED" : "Negative";
      sms += " | Gas: ";
      sms += (gasDetected == 1) ? "DETECTED" : "Negative";
      sms += "\n";
      sms += location;
      sms += "\nPossible early-stage fire or equipment overheat. Monitoring in progress.";

      // Email - LOW
      emailSubject = "[FIRECON] ADVISORY - Abnormal Temperature Detected";
      emailBody = "FIRECON AUTOMATED ADVISORY\n";
      emailBody += "===========================\n\n";
      emailBody += "ALARM LEVEL: LOW\n";
      emailBody += "INCIDENT TYPE: Abnormal temperature rise (Early warning)\n\n";
      emailBody += "The Firecon detection system has recorded abnormally high temperatures at the monitored site. No flames or gas leaks have been detected at this time. The elevated temperature may indicate early-stage fire development, electrical overheating, or other thermal hazards.\n\n";
      emailBody += "This advisory is for situational awareness. No immediate dispatch is required unless conditions escalate. The system will continue to monitor and will automatically issue a higher-level alert if the situation worsens.\n\n";
    }

    // --- Email: append sensor data and footer ---
    emailBody += "SENSOR DATA:\n";
    emailBody += "  Flame Sensor:  ";
    emailBody += (flameDetected == 1) ? "DETECTED" : "Negative";
    emailBody += "\n  Gas Sensor:    ";
    emailBody += (gasDetected == 1) ? "DETECTED" : "Negative";
    emailBody += " (Raw: ";
    emailBody += String(gasSensorValue);
    emailBody += ")\n";

    if (!isnan(temperature))
    {
      emailBody += "  Temperature:   ";
      emailBody += String(temperature, 1);
      emailBody += " C\n";
    }

    if (!isnan(humidity))
    {
      emailBody += "  Humidity:      ";
      emailBody += String(humidity, 1);
      emailBody += " %\n";
    }

    emailBody += "\n";
    emailBody += location;
    emailBody += "\n\nThis is an automated alert generated by the Firecon Fire Detection System. Alerts will repeat at regular intervals while the alarm condition persists.\n";
    emailBody += "\n-- Firecon Fire Detection System (Automated)";

    // Launch email alert in parallel on a separate task.
    EmailTaskParams *emailParams = new EmailTaskParams{emailSubject, emailBody};
    xTaskCreatePinnedToCore(emailTask, "emailTask", 8192, emailParams, 1, nullptr, 1);

    for (size_t i = 0; i < ALERT_PHONE_COUNT; i++)
    {
      if (sendSMS(ALERT_PHONE_NUMBERS[i], sms))
        Serial.printf("[SIM800] Alert SMS sent to %s.\n", ALERT_PHONE_NUMBERS[i]);
      else
        Serial.printf("[SIM800] Alert SMS failed for %s.\n", ALERT_PHONE_NUMBERS[i]);
    }

    smsBusy = false;
  }
}

void setLEDs(bool red, bool yellow, bool green)
{
  digitalWrite(LED_RED, red ? HIGH : LOW);
  digitalWrite(LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(LED_GREEN, green ? HIGH : LOW);
}

bool sendAlertEmail(const String &subject, const String &body)
{
  if (WiFi.status() != WL_CONNECTED)
    return false;

  WiFiClientSecure client;
  client.setInsecure(); // skip certificate verification

  HTTPClient http;
  if (!http.begin(client, RESEND_URL))
    return false;

  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", String("Bearer ") + RESEND_API_KEY);

  // Build the "to" array.
  String toArray = "[";
  for (size_t i = 0; i < ALERT_EMAIL_COUNT; i++)
  {
    if (i > 0)
      toArray += ",";
    toArray += "\"";
    toArray += ALERT_EMAIL_ADDRESSES[i];
    toArray += "\"";
  }
  toArray += "]";

  // Escape body for JSON (replace newlines and quotes).
  String escapedBody = body;
  escapedBody.replace("\\", "\\\\");
  escapedBody.replace("\"", "\\\"");
  escapedBody.replace("\n", "\\n");

  String payload = "{\"from\":\"";
  payload += RESEND_FROM;
  payload += "\",\"to\":";
  payload += toArray;
  payload += ",\"subject\":\"";
  payload += subject;
  payload += "\",\"text\":\"";
  payload += escapedBody;
  payload += "\"}";

  int httpCode = http.POST(payload);
  http.end();

  if (httpCode == 200 || httpCode == 202)
  {
    Serial.println("[EMAIL] Alert email sent.");
    return true;
  }

  Serial.printf("[EMAIL] Failed, HTTP %d\n", httpCode);
  return false;
}

void sendToBlynk()
{
  if (!Blynk.connected())
    return;

  if (!isnan(temperature))
    Blynk.virtualWrite(VPIN_TEMPERATURE, temperature);
  if (!isnan(humidity))
    Blynk.virtualWrite(VPIN_HUMIDITY, humidity);

  Blynk.virtualWrite(VPIN_GAS_VALUE, gasSensorValue);
  Blynk.virtualWrite(VPIN_FLAME, flameDetected);
  Blynk.virtualWrite(VPIN_GAS, gasDetected);
  Blynk.virtualWrite(VPIN_ALERT_LEVEL, alarmStateLabel(currentState));
}
