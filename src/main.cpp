#include <Arduino.h>
#include "config.h"
#include "Sensors.h"
#include "Alarm.h"
#include "Communication.h"

SensorManager sensors;
AlarmManager alarmMgr;
CommunicationManager communication;

void blynkTimerCallback()
{
  communication.sendToBlynk(sensors, alarmMgr);
}

void setup()
{
  Serial.begin(115200);
  delay(100);

  analogReadResolution(10);

  alarmMgr.begin();
  sensors.begin();
  communication.begin(&sensors);
  communication.connectWiFi(blynkTimerCallback);

  // Startup sequence: all LEDs + buzzer for 1.5s, then settle into
  // connection-state indicator (yellow+green = offline, green = connected).
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_YELLOW, HIGH);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(BUZZER_PIN, HIGH);
  delay(1500);
  digitalWrite(LED_RED, LOW);
  digitalWrite(LED_YELLOW, communication.isConnected() ? LOW : HIGH);
  digitalWrite(BUZZER_PIN, LOW);
}

void loop()
{
  sensors.updateGPS();
  communication.runBlynk();
  sensors.readAll();

  AlarmState newState = alarmMgr.computeState(
      sensors.flameDetected,
      sensors.gasDetected,
      sensors.tempDetected);

  if (newState != alarmMgr.currentState)
  {
    alarmMgr.handleStateChange(newState);

    if (newState != STATE_NORMAL)
      communication.queueAlert(newState);

    communication.sendToBlynk(sensors, alarmMgr);
  }

  // Repeat alert every 60s while alarm is active.
  if (alarmMgr.currentState != STATE_NORMAL && !communication.isBusy() &&
      (millis() - communication.lastSmsMs() >= SMS_REPEAT_INTERVAL_MS))
  {
    communication.queueAlert(alarmMgr.currentState);
  }

  alarmMgr.updateBuzzerHold(millis());
  alarmMgr.applyOutputs(millis(), communication.isConnected());

  delay(10);
}
