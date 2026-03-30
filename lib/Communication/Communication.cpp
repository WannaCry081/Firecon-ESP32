#include "env.h"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <BlynkSimpleEsp32.h>

#include "Communication.h"
#include "Sensors.h"
#include "Alarm.h"

// Credentials from env.h
static const char *phoneNumbers[] = ALERT_PHONE_NUMBERS;
static const size_t phoneCount = sizeof(phoneNumbers) / sizeof(phoneNumbers[0]);
static const char *emailAddresses[] = ALERT_EMAIL_LIST;
static const size_t emailCount = sizeof(emailAddresses) / sizeof(emailAddresses[0]);

static CommunicationManager *_taskInstance = nullptr;
static SensorManager *_alertSensors = nullptr;
static BlynkTimer _blynkTimer;

void CommunicationManager::begin(SensorManager *sensors)
{
  _alertSensors = sensors;
  sim800Ready = _initSim800();
  _smsSemaphore = xSemaphoreCreateBinary();
  _taskInstance = this;
  xTaskCreatePinnedToCore(_smsTaskEntry, "smsTask", 4096, nullptr, 1, nullptr, 0);
}

void CommunicationManager::connectWiFi(void (*blynkCallback)())
{
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < WIFI_MAX_ATTEMPTS)
  {
    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_YELLOW, HIGH);
    digitalWrite(LED_GREEN, HIGH);
    delay(250);
    digitalWrite(LED_RED, LOW);
    digitalWrite(LED_YELLOW, LOW);
    digitalWrite(LED_GREEN, LOW);
    delay(250);
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED)
  {
    Blynk.config(BLYNK_AUTH_TOKEN);
    Blynk.connect(BLYNK_CONNECT_TIMEOUT_MS);
    _blynkTimer.setInterval(BLYNK_SEND_INTERVAL_MS, blynkCallback);
  }
}

bool CommunicationManager::isConnected() const
{
  return WiFi.status() == WL_CONNECTED;
}

void CommunicationManager::runBlynk()
{
  if (WiFi.status() == WL_CONNECTED)
  {
    Blynk.run();
    _blynkTimer.run();
  }
}

void CommunicationManager::sendToBlynk(SensorManager &sensors, AlarmManager &alarm)
{
  if (!Blynk.connected())
    return;

  if (!isnan(sensors.temperature))
    Blynk.virtualWrite(VPIN_TEMPERATURE, sensors.temperature);
  if (!isnan(sensors.humidity))
    Blynk.virtualWrite(VPIN_HUMIDITY, sensors.humidity);

  Blynk.virtualWrite(VPIN_GAS_VALUE, sensors.gasSensorValue);
  Blynk.virtualWrite(VPIN_FLAME, sensors.flameDetected);
  Blynk.virtualWrite(VPIN_GAS, sensors.gasDetected);
  Blynk.virtualWrite(VPIN_ALERT_LEVEL, AlarmManager::stateLabel(alarm.currentState));

  Blynk.virtualWrite(VPIN_GSM, sim800Ready ? 1 : 0);
  Blynk.virtualWrite(VPIN_GPS, sensors.gpsHasFix ? 1 : 0);
  Blynk.virtualWrite(VPIN_LATITUDE, sensors.gpsHasFix ? String(sensors.lastValidLat, 6) : "N/A");
  Blynk.virtualWrite(VPIN_LONGITUDE, sensors.gpsHasFix ? String(sensors.lastValidLng, 6) : "N/A");
}

void CommunicationManager::queueAlert(AlarmState state)
{
  if (_smsBusy)
    return;

  _pendingAlertState = state;
  _smsBusy = true;
  _lastSmsMs = millis();
  xSemaphoreGive(_smsSemaphore);
}

// --- SMS / SIM800L ---

bool CommunicationManager::_initSim800()
{
  _sim800Serial.begin(SIM800_BAUD, SERIAL_8N1, SIM800_RX_PIN, SIM800_TX_PIN);
  delay(500);

  for (uint8_t i = 0; i < 5; i++)
  {
    if (_sendSim800Command("AT", "OK", 2000))
    {
      _sendSim800Command("ATE0", "OK", 1000);
      if (_sendSim800Command("AT+CMGF=1", "OK", 2000))
      {
        // Check network registration: stat 1 = home, 5 = roaming
        _sim800Serial.print("AT+CREG?\r\n");
        String creg;
        unsigned long t = millis();
        while (millis() - t < 2000)
          while (_sim800Serial.available())
            creg += (char)_sim800Serial.read();
        bool registered = creg.indexOf(",1") >= 0 || creg.indexOf(",5") >= 0;
        Serial.printf("[SIM800] Network: %s\n", registered ? "registered" : "NOT registered — check SIM/signal");

        Serial.println("[SIM800] Ready.");
        return true;
      }
    }
    delay(500);
  }

  Serial.println("[SIM800] Init failed.");
  return false;
}

bool CommunicationManager::_waitForSim800(const char *expected, uint32_t timeoutMs, const char *altExpected)
{
  String response;
  unsigned long start = millis();

  while (millis() - start < timeoutMs)
  {
    while (_sim800Serial.available() > 0)
    {
      char c = (char)_sim800Serial.read();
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

bool CommunicationManager::_sendSim800Command(const char *command, const char *expected, uint32_t timeoutMs)
{
  while (_sim800Serial.available() > 0)
    _sim800Serial.read();

  _sim800Serial.print(command);
  _sim800Serial.print("\r\n");
  return _waitForSim800(expected, timeoutMs, nullptr);
}

bool CommunicationManager::sendSMS(const String &phone, const String &message)
{
  if (!sim800Ready)
  {
    sim800Ready = _initSim800();
    if (!sim800Ready)
    {
      Serial.println("[SIM800] sendSMS: module not ready.");
      return false;
    }
  }

  if (!_sendSim800Command("AT+CMGF=1", "OK", 2000))
  {
    Serial.println("[SIM800] sendSMS: AT+CMGF=1 failed.");
    return false;
  }

  while (_sim800Serial.available() > 0)
    _sim800Serial.read();

  Serial.printf("[SIM800] Sending to %s...\n", phone.c_str());

  _sim800Serial.print("AT+CMGS=\"");
  _sim800Serial.print(phone);
  _sim800Serial.print("\"\r\n");

  if (!_waitForSim800(">", 5000, nullptr))
  {
    Serial.println("[SIM800] sendSMS: no '>' prompt — check network registration.");
    return false;
  }

  _sim800Serial.print(message);
  delay(200);              // let message bytes flush before CTRL+Z
  _sim800Serial.write(26); // CTRL+Z

  bool ok = _waitForSim800("+CMGS:", 15000, "OK");
  if (!ok)
    Serial.println("[SIM800] sendSMS: no +CMGS confirmation — send timed out.");
  return ok;
}

// --- Email via Resend ---

bool CommunicationManager::sendAlertEmail(const String &subject, const String &body)
{
  if (WiFi.status() != WL_CONNECTED)
    return false;

  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient http;
  if (!http.begin(client, RESEND_URL))
    return false;

  http.addHeader("Content-Type", "application/json");
  http.addHeader("Authorization", String("Bearer ") + RESEND_API_KEY);

  String toArray = "[";
  for (size_t i = 0; i < emailCount; i++)
  {
    if (i > 0)
      toArray += ",";
    toArray += "\"";
    toArray += emailAddresses[i];
    toArray += "\"";
  }
  toArray += "]";

  String escapedBody = body;
  escapedBody.replace("\\", "\\\\");
  escapedBody.replace("\"", "\\\"");
  escapedBody.replace("\n", "\\n");

  String payload = "{\"from\":\"";
  payload += RESEND_FROM_ADDRESS;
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

// --- FreeRTOS alert task ---

struct EmailTaskParams
{
  String subject;
  String body;
  CommunicationManager *comms;
};

static void emailTask(void *param)
{
  EmailTaskParams *p = (EmailTaskParams *)param;
  p->comms->sendAlertEmail(p->subject, p->body);
  delete p;
  vTaskDelete(nullptr);
}

void CommunicationManager::_smsTaskEntry(void *param)
{
  (void)param;
  _taskInstance->_smsTaskLoop();
}

void CommunicationManager::_smsTaskLoop()
{
  for (;;)
  {
    xSemaphoreTake(_smsSemaphore, portMAX_DELAY);

    SensorManager::Snapshot snap;
    String location = "Location: unavailable";
    if (_alertSensors)
    {
      snap = _alertSensors->getSnapshot();
      location = snap.locationText;
    }
    int flame      = snap.flameDetected;
    int gas        = snap.gasDetected;
    int gasVal     = snap.gasSensorValue;
    float temp     = snap.temperature;
    float hum      = snap.humidity;
    bool gpsHasFix = snap.gpsHasFix;
    double lat     = snap.lastValidLat;
    double lng     = snap.lastValidLng;

    String sms;
    String emailSubject;
    String emailBody;

    // Sensor value strings shared by all notification levels.
    String flameStr = (flame == 1) ? "DETECTED" : "Negative";
    String gasStr   = (gas == 1)   ? "DETECTED" : "Negative";
    String tempStr  = !isnan(temp) ? String(temp, 1) + "C" : "N/A";
    String latStr   = gpsHasFix    ? String(lat, 6)  : "N/A";
    String lngStr   = gpsHasFix    ? String(lng, 6)  : "N/A";

    if (_pendingAlertState == STATE_HIGH)
    {
      sms = SMS_HIGH_HEADER;
      sms += "- Flame Sensor: " + flameStr + "\n";
      sms += "- Gas Sensor: " + gasStr + " (" + String(gasVal) + ")\n";
      if (!isnan(temp))
        sms += "- Temperature: " + tempStr + "\n";
      sms += "- Latitude: " + latStr + "\n";
      sms += "- Longitude: " + lngStr + "\n";
      sms += "- " + location;
      sms += SMS_HIGH_FOOTER;

      emailSubject = EMAIL_HIGH_SUBJECT;
      emailBody    = EMAIL_HIGH_BODY;
    }
    else if (_pendingAlertState == STATE_MEDIUM)
    {
      sms = SMS_MEDIUM_HEADER;
      sms += "- Gas Sensor: DETECTED (" + String(gasVal) + ")\n";
      sms += "- Flame Sensor: " + flameStr + "\n";
      if (!isnan(temp))
        sms += "- Temperature: " + tempStr + "\n";
      sms += "- Latitude: " + latStr + "\n";
      sms += "- Longitude: " + lngStr + "\n";
      sms += "- " + location;
      sms += SMS_MEDIUM_FOOTER;

      emailSubject = EMAIL_MEDIUM_SUBJECT;
      emailBody    = EMAIL_MEDIUM_BODY;
    }
    else
    {
      sms = SMS_LOW_HEADER;
      sms += "- Temperature: " + tempStr + "\n";
      sms += "- Flame Sensor: " + flameStr + "\n";
      sms += "- Gas Sensor: " + gasStr + "\n";
      sms += "- Latitude: " + latStr + "\n";
      sms += "- Longitude: " + lngStr + "\n";
      sms += "- " + location;
      sms += SMS_LOW_FOOTER;

      emailSubject = EMAIL_LOW_SUBJECT;
      emailBody    = EMAIL_LOW_BODY;
    }

    // Append sensor data to email
    emailBody += "SENSOR DATA:\n";
    emailBody += "- Flame Sensor Reading: " + flameStr + "\n";
    emailBody += "- Gas Sensor Reading: " + gasStr + " (Raw: " + String(gasVal) + ")\n";
    if (!isnan(temp))
      emailBody += "- Temperature: " + String(temp, 1) + " C\n";
    if (!isnan(hum))
      emailBody += "- Humidity: " + String(hum, 1) + " %\n";
    emailBody += "- Latitude: " + latStr + "\n";
    emailBody += "- Longitude: " + lngStr + "\n";
    emailBody += "\n" + location + EMAIL_FOOTER;

    // Launch email on separate core
    EmailTaskParams *emailParams = new EmailTaskParams{emailSubject, emailBody, this};
    xTaskCreatePinnedToCore(emailTask, "emailTask", 8192, emailParams, 1, nullptr, 1);

    // Send SMS to all recipients
    for (size_t i = 0; i < phoneCount; i++)
    {
      if (sendSMS(phoneNumbers[i], sms))
        Serial.printf("[SIM800] Alert SMS sent to %s.\n", phoneNumbers[i]);
      else
        Serial.printf("[SIM800] Alert SMS failed for %s.\n", phoneNumbers[i]);
    }

    _smsBusy = false;
  }
}
