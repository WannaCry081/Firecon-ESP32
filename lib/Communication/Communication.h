#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <Arduino.h>
#include "config.h"

class SensorManager;
class AlarmManager;

class CommunicationManager
{
public:
  bool sim800Ready = false;

  void begin(SensorManager *sensors);
  void connectWiFi(void (*blynkCallback)());
  void runBlynk();
  void sendToBlynk(SensorManager &sensors, AlarmManager &alarm);
  void queueAlert(AlarmState state);
  bool sendSMS(const String &phone, const String &message);
  bool sendAlertEmail(const String &subject, const String &body);
  bool isBusy() const { return _smsBusy; }
  bool isConnected() const;
  unsigned long lastSmsMs() const { return _lastSmsMs; }

private:
  HardwareSerial _sim800Serial{2};
  SemaphoreHandle_t _smsSemaphore = nullptr;
  volatile AlarmState _pendingAlertState = STATE_NORMAL;
  volatile bool _smsBusy = false;
  unsigned long _lastSmsMs = 0;

  bool _waitForSim800(const char *expected, uint32_t timeoutMs, const char *altExpected = nullptr);
  bool _sendSim800Command(const char *command, const char *expected, uint32_t timeoutMs);
  bool _initSim800();

  static void _smsTaskEntry(void *param);
  void _smsTaskLoop();
};

#endif
