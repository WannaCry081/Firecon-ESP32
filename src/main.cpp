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

const char *RESEND_API_KEY = "re_xxxxxxxxx";
const char *RESEND_URL = "https://api.resend.com/emails";
const char *RESEND_FROM = "FireCon <onboarding@resend.dev>";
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
    delay(500);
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

  if (previousState == STATE_NORMAL && newState != STATE_NORMAL)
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
    gps.encode(gpsSerial.read());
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
  if (gps.location.isValid() && gps.location.age() < 15000)
  {
    String lat = String(gps.location.lat(), 6);
    String lng = String(gps.location.lng(), 6);
    return "Location: https://maps.google.com/?q=" + lat + "," + lng;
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

    String message = "Fire Alert: ";
    message += alarmStateLabel(pendingAlertState);
    message += "\nFlame: ";
    message += (flameDetected == 1) ? "YES" : "NO";
    message += ", Gas: ";
    message += (gasDetected == 1) ? "YES" : "NO";
    message += ", MQ6: ";
    message += String(gasSensorValue);

    if (!isnan(temperature))
    {
      message += "\nTemp: ";
      message += String(temperature, 1);
      message += " C";
    }

    if (!isnan(humidity))
    {
      message += "\nHumidity: ";
      message += String(humidity, 1);
      message += " %";
    }

    message += "\n";
    message += buildLocationText();

    for (size_t i = 0; i < ALERT_PHONE_COUNT; i++)
    {
      if (sendSMS(ALERT_PHONE_NUMBERS[i], message))
        Serial.printf("[SIM800] Alert SMS sent to %s.\n", ALERT_PHONE_NUMBERS[i]);
      else
        Serial.printf("[SIM800] Alert SMS failed for %s.\n", ALERT_PHONE_NUMBERS[i]);
    }

    // Send email alert via Resend.
    String emailSubject = "Fire Alert: ";
    emailSubject += alarmStateLabel(pendingAlertState);

    String emailBody = "<p><strong>Fire Alert: ";
    emailBody += alarmStateLabel(pendingAlertState);
    emailBody += "</strong></p>";
    emailBody += "<p>Flame: ";
    emailBody += (flameDetected == 1) ? "YES" : "NO";
    emailBody += " | Gas: ";
    emailBody += (gasDetected == 1) ? "YES" : "NO";
    emailBody += " | MQ6: ";
    emailBody += String(gasSensorValue);
    emailBody += "</p>";

    if (!isnan(temperature))
    {
      emailBody += "<p>Temp: ";
      emailBody += String(temperature, 1);
      emailBody += " &deg;C</p>";
    }

    if (!isnan(humidity))
    {
      emailBody += "<p>Humidity: ";
      emailBody += String(humidity, 1);
      emailBody += " %</p>";
    }

    emailBody += "<p>";
    emailBody += buildLocationText();
    emailBody += "</p>";

    if (sendAlertEmail(emailSubject, emailBody))
      Serial.println("[RESEND] Alert email sent.");
    else
      Serial.println("[RESEND] Alert email failed.");

    smsBusy = false;
  }
}

bool sendAlertEmail(const String &subject, const String &body)
{
  if (WiFi.status() != WL_CONNECTED)
    return false;

  // Build the "to" JSON array from the email addresses array.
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

  String jsonBody = "{\"from\":\"";
  jsonBody += RESEND_FROM;
  jsonBody += "\",\"to\":";
  jsonBody += toArray;
  jsonBody += ",\"subject\":\"";
  jsonBody += subject;
  jsonBody += "\",\"html\":\"";
  jsonBody += body;
  jsonBody += "\"}";

  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient https;
  if (!https.begin(client, RESEND_URL))
  {
    Serial.println("[RESEND] Connection failed.");
    return false;
  }

  https.addHeader("Content-Type", "application/json");
  https.addHeader("Authorization", String("Bearer ") + RESEND_API_KEY);

  int httpCode = https.POST(jsonBody);
  String response = https.getString();
  https.end();

  Serial.printf("[RESEND] HTTP %d: %s\n", httpCode, response.c_str());
  return httpCode >= 200 && httpCode < 300;
}

void setLEDs(bool red, bool yellow, bool green)
{
  digitalWrite(LED_RED, red ? HIGH : LOW);
  digitalWrite(LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(LED_GREEN, green ? HIGH : LOW);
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
