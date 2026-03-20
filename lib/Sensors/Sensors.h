#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include <DHT.h>
#include <TinyGPS++.h>
#include "config.h"

class SensorManager
{
public:
  // Current readings
  int flameDetected = 0;
  int gasDetected = 0;
  int tempDetected = 0;
  int gasSensorValue = 0;
  float temperature = NAN;
  float humidity = NAN;

  // GPS state
  double lastValidLat = 0.0;
  double lastValidLng = 0.0;
  bool gpsHasFix = false;

  void begin();
  void readAll();
  void updateGPS();
  String buildLocationText();

private:
  DHT _dht{DHT_PIN, DHT_TYPE};
  TinyGPSPlus _gps;
  HardwareSerial _gpsSerial{1};

  int _flameCounter = 0;
  unsigned long _lastDhtReadMs = 0;
  uint8_t _dhtFailCount = 0;
  unsigned long _lastGpsDebugMs = 0;

  void _readFlame();
  void _readGas();
  void _updateDHT();
};

#endif
