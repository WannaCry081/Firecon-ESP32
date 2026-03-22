#include "Sensors.h"

void SensorManager::begin()
{
  pinMode(FLAME_1, INPUT_PULLUP);
  pinMode(FLAME_2, INPUT_PULLUP);
  pinMode(FLAME_3, INPUT_PULLUP);
  pinMode(FLAME_4, INPUT_PULLUP);

  _dht.begin();
  delay(1000);

  _gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("[GPS] UART ready.");
}

void SensorManager::readAll()
{
  _readFlame();
  _readGas();
  _updateDHT();
}

void SensorManager::_readFlame()
{
  bool flameRaw = (digitalRead(FLAME_1) == LOW) ||
                  (digitalRead(FLAME_2) == LOW) ||
                  (digitalRead(FLAME_3) == LOW) ||
                  (digitalRead(FLAME_4) == LOW);

  if (flameRaw)
    _flameCounter = min(_flameCounter + 1, FLAME_ON_THRESHOLD);
  else
    _flameCounter = max(_flameCounter - 1, -FLAME_OFF_THRESHOLD);

  if (_flameCounter >= FLAME_ON_THRESHOLD)
    flameDetected = 1;
  else if (_flameCounter <= -FLAME_OFF_THRESHOLD)
    flameDetected = 0;
}

void SensorManager::_readGas()
{
  gasSensorValue = analogRead(MQ6_AO);
  if (gasSensorValue >= GAS_ON_THRESHOLD)
    gasDetected = 1;
  else if (gasSensorValue <= GAS_OFF_THRESHOLD)
    gasDetected = 0;
}

void SensorManager::_updateDHT()
{
  unsigned long now = millis();
  if (now - _lastDhtReadMs < DHT_INTERVAL_MS)
    return;

  _lastDhtReadMs = now;

  float t = NAN;
  float h = NAN;

  for (uint8_t i = 0; i < DHT_READ_RETRIES; i++)
  {
    t = _dht.readTemperature();
    h = _dht.readHumidity();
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
    _dhtFailCount++;
    Serial.println("[DHT] Read failed.");
    if (_dhtFailCount >= 5)
    {
      Serial.println("[DHT] Reinitializing sensor...");
      _dht.begin();
      _dhtFailCount = 0;
    }
  }
  else
  {
    _dhtFailCount = 0;
  }
}

void SensorManager::updateGPS()
{
  while (_gpsSerial.available() > 0)
  {
    char c = (char)_gpsSerial.read();
    _gps.encode(c);

    if (millis() < 120000)
      Serial.print(c);
  }

  if (_gps.location.isValid() && _gps.location.age() < 15000)
  {
    lastValidLat = _gps.location.lat();
    lastValidLng = _gps.location.lng();
    gpsHasFix = true;
  }

  unsigned long now = millis();
  if (now - _lastGpsDebugMs >= GPS_DEBUG_INTERVAL_MS)
  {
    _lastGpsDebugMs = now;
    Serial.printf("[GPS] chars=%lu sats=%d valid=%d age=%lums fix=%s",
                  _gps.charsProcessed(), _gps.satellites.value(),
                  _gps.location.isValid(), _gps.location.age(),
                  gpsHasFix ? "YES" : "NO");
    if (gpsHasFix)
      Serial.printf(" lat=%.6f lng=%.6f", lastValidLat, lastValidLng);
    Serial.println();

    if (_gps.charsProcessed() < 10)
      Serial.println("[GPS] WARNING: No data received. Check wiring: GPS TX -> ESP32 GPIO13, or try swapping RX/TX wires.");
  }
}

String SensorManager::buildLocationText()
{
  if (_gps.location.isValid() && _gps.location.age() < 15000)
  {
    String lat = String(_gps.location.lat(), 6);
    String lng = String(_gps.location.lng(), 6);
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
