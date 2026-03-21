#include "Alarm.h"

void AlarmManager::begin()
{
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
}

AlarmState AlarmManager::computeState(int flame, int gas, int temp)
{
  bool flameActive = (flame == 1);
  bool gasActive = (gas == 1);
  bool tempActive = (temp == 1);

  if (flameActive)
    return STATE_HIGH;
  if (gasActive && tempActive)
    return STATE_HIGH;
  if (gasActive)
    return STATE_MEDIUM;
  if (tempActive)
    return STATE_LOW;

  return STATE_NORMAL;
}

void AlarmManager::handleStateChange(AlarmState newState)
{
  AlarmState previousState = currentState;
  currentState = newState;

  unsigned long now = millis();

  if (previousState != STATE_NORMAL && newState == STATE_NORMAL)
  {
    _buzzerState = previousState;
    _buzzerHoldActive = true;
    _buzzerHoldUntilMs = now + BUZZER_HOLD_MS;
    _primeBuzzer(_buzzerState, now);
    return;
  }

  _buzzerHoldActive = false;
  _buzzerState = newState;
  _primeBuzzer(_buzzerState, now);
}

void AlarmManager::updateBuzzerHold(unsigned long now)
{
  if (!_buzzerHoldActive)
    return;

  if ((long)(now - _buzzerHoldUntilMs) >= 0)
  {
    _buzzerHoldActive = false;
    _buzzerState = currentState;
    _primeBuzzer(_buzzerState, now);
  }
}

void AlarmManager::applyOutputs(unsigned long now, bool wifiConnected)
{
  AlarmState ledState = _buzzerHoldActive ? _buzzerState : currentState;

  switch (ledState)
  {
  case STATE_HIGH:
    _setLEDs(true, false, false);
    break;
  case STATE_MEDIUM:
    _setLEDs(false, true, false);
    break;
  case STATE_LOW:
    _setLEDs(false, true, true);
    break;
  case STATE_NORMAL:
  default:
    // Yellow + green when offline; green only when connected.
    _setLEDs(false, !wifiConnected, true);
    break;
  }

  _applyBuzzer(_buzzerState, now);
}

const char *AlarmManager::stateLabel(AlarmState state)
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

void AlarmManager::_setLEDs(bool red, bool yellow, bool green)
{
  digitalWrite(LED_RED, red ? HIGH : LOW);
  digitalWrite(LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(LED_GREEN, green ? HIGH : LOW);
}

void AlarmManager::_primeBuzzer(AlarmState state, unsigned long now)
{
  _lastBuzzerToggleMs = now;

  if (state == STATE_HIGH)
  {
    _buzzerOn = true;
    digitalWrite(BUZZER_PIN, HIGH);
    return;
  }

  if (state == STATE_LOW || state == STATE_MEDIUM)
  {
    _buzzerOn = false;
    digitalWrite(BUZZER_PIN, LOW);
    if (state == STATE_MEDIUM)
      _lastBuzzerToggleMs = now - GAS_BEEP_INTERVAL_MS;
    else
      _lastBuzzerToggleMs = now - TEMP_BEEP_INTERVAL_MS;
    return;
  }

  _buzzerOn = false;
  digitalWrite(BUZZER_PIN, LOW);
}

void AlarmManager::_applyBuzzer(AlarmState state, unsigned long now)
{
  if (state == STATE_HIGH)
  {
    _buzzerOn = true;
    digitalWrite(BUZZER_PIN, HIGH);
    return;
  }

  if (state == STATE_LOW || state == STATE_MEDIUM)
  {
    if (state == STATE_MEDIUM)
      _updatePeriodicBuzzer(now, GAS_BEEP_INTERVAL_MS);
    else
      _updatePeriodicBuzzer(now, TEMP_BEEP_INTERVAL_MS);
    return;
  }

  _buzzerOn = false;
  digitalWrite(BUZZER_PIN, LOW);
}

void AlarmManager::_updatePeriodicBuzzer(unsigned long now, unsigned long intervalMs)
{
  if (_buzzerOn)
  {
    if (now - _lastBuzzerToggleMs >= ALERT_BEEP_ON_MS)
    {
      _buzzerOn = false;
      digitalWrite(BUZZER_PIN, LOW);
      _lastBuzzerToggleMs = now;
    }
  }
  else
  {
    if (now - _lastBuzzerToggleMs >= intervalMs)
    {
      _buzzerOn = true;
      digitalWrite(BUZZER_PIN, HIGH);
      _lastBuzzerToggleMs = now;
    }
  }
}
