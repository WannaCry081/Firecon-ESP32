#ifndef ALARM_H
#define ALARM_H

#include <Arduino.h>
#include "config.h"

class AlarmManager
{
public:
  AlarmState currentState = STATE_NORMAL;

  void begin();
  AlarmState computeState(int flame, int gas, int temp);
  void handleStateChange(AlarmState newState);
  void updateBuzzerHold(unsigned long now);
  void applyOutputs(unsigned long now, bool wifiConnected);
  static const char *stateLabel(AlarmState state);

private:
  AlarmState _buzzerState = STATE_NORMAL;
  bool _buzzerHoldActive = false;
  unsigned long _buzzerHoldUntilMs = 0;
  unsigned long _lastBuzzerToggleMs = 0;
  bool _buzzerOn = false;

  void _setLEDs(bool red, bool yellow, bool green);
  void _primeBuzzer(AlarmState state, unsigned long now);
  void _applyBuzzer(AlarmState state, unsigned long now);
  void _updatePeriodicBuzzer(unsigned long now, unsigned long intervalMs);
};

#endif
