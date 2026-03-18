#define BLYNK_TEMPLATE_ID "YOUR_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "YOUR_TEMPLATE_NAME"
#define BLYNK_AUTH_TOKEN "YOUR_AUTH_TOKEN"
#define BLYNK_PRINT Serial

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <BlynkSimpleEsp32.h>
#include <DHT.h>

/*
 * Configuration
 */

const char *SSID_NAME = "YOUR_WIFI_NAME";
const char *SSID_PASSWORD = "YOUR_WIFI_PASSWORD";

const int GAS_THRESHOLD = 500;
const float TEMP_THRESHOLD = 60.0f;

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

// Set to true for common-anode/active-low traffic light modules.
const bool LED_ACTIVE_LOW = true;

// Receiver ESP32 MAC (the board that has GPS + SIM800L)
// Example: {0x24, 0x6F, 0x28, 0xAA, 0xBB, 0xCC}
uint8_t SMS_NODE_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

struct __attribute__((packed)) AlertSignalPacket
{
  uint8_t packetType; // 1 = alert packet
  uint8_t alarmState;
  uint8_t flameDetected;
  uint8_t gasDetected;
  uint16_t gasSensorValue;
  float temperature; // -127 if invalid
  float humidity;    // -1 if invalid
};

/*
 * Globals
 */

DHT dht(DHT_PIN, DHT_TYPE);
BlynkTimer blynkTimer;

int flameDetected = 0;
int gasDetected = 0;
int gasSensorValue = 0;
float temperature = NAN;
float humidity = NAN;

int flameCounter = 0;
const int FLAME_ON_THRESHOLD = 3;
const int FLAME_OFF_THRESHOLD = 10;

AlarmState currentState = STATE_NORMAL;
bool alertSentForState = false;

unsigned long lastDhtReadMs = 0;
const unsigned long DHT_INTERVAL_MS = 3000;
const uint8_t DHT_READ_RETRIES = 3;
uint8_t dhtFailCount = 0;

unsigned long lastBuzzerToggleMs = 0;
unsigned long lastLowFlashMs = 0;
bool buzzerOn = false;
bool lowFlashPhase = false;
const unsigned long ALERT_BEEP_INTERVAL_MS = 1000; // one beep every 1 second
const unsigned long ALERT_BEEP_ON_MS = 200;        // buzzer ON pulse length

bool espNowReady = false;

/*
 * Function declarations
 */

void readSensors();
void updateDHT();
AlarmState computeAlarmState();
void onStateChanged(AlarmState newState);
void applyOutputs(AlarmState state);
void updatePeriodicBuzzer(unsigned long now);
bool initEspNow();
void onEspNowSend(const uint8_t *macAddr, esp_now_send_status_t status);
void sendAlertSignal(AlarmState state);
void sendToBlynk();
void setLEDs(bool red, bool yellow, bool green);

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

  espNowReady = initEspNow();

  setLEDs(true, true, true);
  digitalWrite(BUZZER_PIN, HIGH);
  delay(1500);
  setLEDs(false, false, true);
  digitalWrite(BUZZER_PIN, LOW);
}

void loop()
{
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

  applyOutputs(currentState);

  if (currentState != STATE_NORMAL && !alertSentForState)
  {
    sendAlertSignal(currentState);
    alertSentForState = true;
  }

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
  gasDetected = (gasSensorValue >= GAS_THRESHOLD) ? 1 : 0;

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
    temperature = t;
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
  if (flameDetected == 1)
    return STATE_HIGH;

  if (gasSensorValue >= GAS_THRESHOLD)
    return STATE_MEDIUM;

  if (!isnan(temperature) && temperature >= TEMP_THRESHOLD)
    return STATE_LOW;

  return STATE_NORMAL;
}

void onStateChanged(AlarmState newState)
{
  currentState = newState;
  alertSentForState = (newState == STATE_NORMAL);

  unsigned long now = millis();
  lastBuzzerToggleMs = now;
  lastLowFlashMs = now;
  lowFlashPhase = false;

  buzzerOn = (newState == STATE_HIGH);
  digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);

  // Start periodic beep immediately for LOW/MEDIUM states.
  if (newState == STATE_LOW || newState == STATE_MEDIUM)
  {
    lastBuzzerToggleMs = now - ALERT_BEEP_INTERVAL_MS;
  }
}

void updatePeriodicBuzzer(unsigned long now)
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
    if (now - lastBuzzerToggleMs >= ALERT_BEEP_INTERVAL_MS)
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

  switch (state)
  {
  case STATE_HIGH:
    setLEDs(true, false, false);
    digitalWrite(BUZZER_PIN, HIGH);
    buzzerOn = true;
    break;

  case STATE_MEDIUM:
    setLEDs(false, true, false);
    updatePeriodicBuzzer(now);
    break;

  case STATE_LOW:
    updatePeriodicBuzzer(now);

    if (now - lastLowFlashMs >= 500)
    {
      lowFlashPhase = !lowFlashPhase;
      // alternate green and yellow
      setLEDs(false, !lowFlashPhase, lowFlashPhase);
      lastLowFlashMs = now;
    }
    break;

  case STATE_NORMAL:
  default:
    setLEDs(false, false, true);
    digitalWrite(BUZZER_PIN, LOW);
    buzzerOn = false;
    break;
  }
}

bool initEspNow()
{
  if (esp_now_init() != ESP_OK)
  {
    Serial.println("[ESP-NOW] Init failed.");
    return false;
  }

  esp_now_register_send_cb(onEspNowSend);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, SMS_NODE_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;

  if (!esp_now_is_peer_exist(SMS_NODE_MAC))
  {
    if (esp_now_add_peer(&peer) != ESP_OK)
    {
      Serial.println("[ESP-NOW] Add peer failed.");
      return false;
    }
  }

  Serial.println("[ESP-NOW] Ready.");
  return true;
}

void onEspNowSend(const uint8_t *macAddr, esp_now_send_status_t status)
{
  (void)macAddr;
  Serial.print("[ESP-NOW] Delivery: ");
  Serial.println(status == ESP_NOW_SEND_SUCCESS ? "success" : "failed");
}

void sendAlertSignal(AlarmState state)
{
  if (!espNowReady)
  {
    Serial.println("[ESP-NOW] Not ready, alert not sent.");
    return;
  }

  AlertSignalPacket packet = {};
  packet.packetType = 1;
  packet.alarmState = (uint8_t)state;
  packet.flameDetected = (uint8_t)flameDetected;
  packet.gasDetected = (uint8_t)gasDetected;
  packet.gasSensorValue = (uint16_t)gasSensorValue;
  packet.temperature = isnan(temperature) ? -127.0f : temperature;
  packet.humidity = isnan(humidity) ? -1.0f : humidity;

  esp_err_t err = esp_now_send(SMS_NODE_MAC, (const uint8_t *)&packet, sizeof(packet));
  if (err != ESP_OK)
  {
    Serial.print("[ESP-NOW] Send failed: ");
    Serial.println((int)err);
  }
  else
  {
    Serial.print("[ESP-NOW] Alert sent, state=");
    Serial.println((int)state);
  }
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
  Blynk.virtualWrite(VPIN_ALERT_LEVEL, (int)currentState);
}
