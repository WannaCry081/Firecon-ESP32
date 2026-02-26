#include <Arduino.h>

// Include necessary libraries for WIFI
#include <SD.h>
#include <WiFi.h>
#include <Update.h>

// Library for Serial communication
#include <HardwareSerial.h>

// Library for GPS module
#include <TinyGPSPlus.h>

/*
 * --- Constants ---
 */

// Wifi credentials
const String SSID_NAME = "your_ssid";
const String SSID_PASSWORD = "your_password";

// Emergency contact number for SIM800L alerts
const String EMERGENCY_PHONE = "+639762080097";

// Thresholds
const float TEMP_THRESHOLD = 50.0;                 // Temperature threshold in Celsius
const int GAS_THRESHOLD = 400;                     // Gas sensor threshold (0-1023)
const unsigned long SMS_COOLDOWN = 60000;          // 60 seconds between SMS alerts
const int ALERT_CONFIRMATION_COUNT = 3;            // Consecutive readings to confirm alert
const unsigned long ALARM_COOLDOWN = 300000;       // 5 minutes (300000 ms) cooldown after alarm resets
const unsigned long BUZZER_REPEAT_INTERVAL = 2000; // Repeat buzzer every 2 seconds while alert active

// Alert states
enum AlertLevel
{
  NORMAL,
  COOLDOWN, // System in cooldown after alarm reset
  TEMPERATURE_WARNING,
  GAS_DETECTED,
  FLAME_DETECTED,
  EMERGENCY_FIRE_GAS
};

/*
 * --- PIN Connection ---
 */

const uint8_t BUZZER_PIN = 13;
const uint8_t LED_PINS[] = {27, 26, 25}; // Green - 27, Yellow - 26, Red - 25

// Arduino Nano pins
const uint8_t NANO_RX = 32;
const uint8_t NANO_TX = 33;

// GSM pins
const uint8_t GSM_RX = 16; // GPIO16 for GSM RX
const uint8_t GSM_TX = 17; // GPIO17 for GSM TX

// GPS pins
const uint8_t GPS_RX = 14; // GPIO14 for GPS RX
const uint8_t GPS_TX = 12; // GPIO12 for GPS TX

HardwareSerial NanoSerial(2); // UART2 for Nano communication
HardwareSerial GSMSerial(1);  // UART1 for SIM800L GSM module
HardwareSerial GPSSerial(0);  // UART0 for GPS (remapped pins, Serial disabled for production)

TinyGPSPlus gps;

// Global state variables
AlertLevel currentAlertLevel = NORMAL;
AlertLevel previousAlertLevel = NORMAL;
unsigned long lastSMSTime = 0;
unsigned long lastAlertResetTime = 0xFFFFFFFF; // Track when last alarm was cleared (initialized to max to prevent false cooldown at boot)
unsigned long lastBuzzerTime = 0;              // Track last buzzer beep time for continuous beeping
int alertConfirmationCounter = 0;
String lineBuffer = "";

// Cached GPS data (updated continuously in loop)
double cachedLat = 0.0;
double cachedLng = 0.0;
double cachedAltitude = 0.0;
int cachedSatellites = 0;

// Function declarations
void getNanoData(String &line, int &flameDetected, int &gasDetected, int &gasSensorValue, float &temperature, float &humidity);
void getGPSData(double &lat, double &lng, double &altitude, double &speed, int &satellites);
void sendSMSAlert(String phoneNumber, String message);
void initGSM();
void handleAlertLevel(AlertLevel level, int flameDetected, int gasDetected, int gasSensorValue, float temperature);
void activateBuzzer(int beeps);
String buildAlertMessage(AlertLevel level, int gasSensorValue, float temperature, float humidity);
int getBuzzerBeepCount(AlertLevel level);
void updateDisplay(AlertLevel level, float temperature, float humidity, bool inCooldown, unsigned long cooldownElapsed);
void setLEDs(uint8_t green, uint8_t yellow, uint8_t red);

void setup()
{
  // Initialize Serial communication FIRST for debugging
  Serial.begin(115200);
  delay(100); // Give serial time to initialize
  Serial.println("\n\nFirecon ESP32 Starting...");

  // Connects to Wifi network
  Serial.println("Connecting to WiFi...");
  WiFi.begin(SSID_NAME.c_str(), SSID_PASSWORD.c_str());
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nConnected to WiFi!");

  // Initialize UART communication
  NanoSerial.begin(9600, SERIAL_8N1, NANO_RX, NANO_TX);
  GSMSerial.begin(9600, SERIAL_8N1, GSM_RX, GSM_TX);
  GPSSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);

  // Initialize GSM module
  initGSM();

  // Initialize buzzer and LEDs
  pinMode(BUZZER_PIN, OUTPUT);
  for (uint8_t led : LED_PINS)
  {
    pinMode(led, OUTPUT);
  }

  // Set initial LED state (Green = System Ready)
  setLEDs(HIGH, LOW, LOW);

  Serial.println("System initialized and ready!");
}

void loop()
{
  static int flameDetected = -1;
  static int gasDetected = -1;
  static int gasSensorValue = -1;
  static float temperature = NAN;
  static float humidity = NAN;

  // Get sensor data from Arduino Nano
  getNanoData(lineBuffer, flameDetected, gasDetected, gasSensorValue, temperature, humidity);

  // Feed GPS data continuously (non-blocking)
  while (GPSSerial.available() > 0)
  {
    gps.encode(GPSSerial.read());
  }

  // Update cached GPS data if valid
  if (gps.location.isValid())
  {
    cachedLat = gps.location.lat();
    cachedLng = gps.location.lng();
  }
  if (gps.altitude.isValid())
  {
    cachedAltitude = gps.altitude.meters();
  }
  if (gps.satellites.isValid())
  {
    cachedSatellites = gps.satellites.value();
  }

  // Check if we're still in cooldown period
  unsigned long currentTime = millis();

  // Handle millis() overflow safely (occurs every ~49 days)
  bool inCooldown = false;
  if (lastAlertResetTime != 0xFFFFFFFF) // Check if cooldown has ever been set
  {
    // Calculate elapsed time accounting for potential overflow
    unsigned long elapsed = currentTime - lastAlertResetTime;
    inCooldown = (elapsed < ALARM_COOLDOWN);

    // Check if cooldown just expired
    if (!inCooldown && currentAlertLevel == COOLDOWN)
    {
      Serial.println("Cooldown expired - system ready");
      currentAlertLevel = NORMAL;
      previousAlertLevel = NORMAL;
      lastAlertResetTime = 0xFFFFFFFF; // Reset to initial state
      setLEDs(HIGH, LOW, LOW);         // Green LED
    }
  }

  // Only process if we have valid sensor data
  if (flameDetected != -1 && gasDetected != -1)
  {
    AlertLevel detectedLevel = NORMAL;

    // If in cooldown, show cooldown state regardless of sensors
    if (inCooldown)
    {
      detectedLevel = COOLDOWN;
    }
    else
    {
      // Priority 1: Check for flame + gas (EMERGENCY)
      if (flameDetected == 1 && gasDetected == 1)
      {
        detectedLevel = EMERGENCY_FIRE_GAS;
      }
      // Priority 2: Check for flame only
      else if (flameDetected == 1)
      {
        detectedLevel = FLAME_DETECTED;
      }
      // Priority 3: Check for gas only
      else if (gasDetected == 1 || gasSensorValue > GAS_THRESHOLD)
      {
        detectedLevel = GAS_DETECTED;
      }
      // Priority 4: Check for high temperature
      else if (!isnan(temperature) && temperature > TEMP_THRESHOLD)
      {
        detectedLevel = TEMPERATURE_WARNING;
      }
      // All normal
      else
      {
        detectedLevel = NORMAL;
      }
    }

    // Confirm alert with multiple consecutive readings to avoid false positives
    if (detectedLevel != NORMAL && detectedLevel != COOLDOWN)
    {
      if (detectedLevel == currentAlertLevel)
      {
        alertConfirmationCounter++;
      }
      else
      {
        alertConfirmationCounter = 1;
        currentAlertLevel = detectedLevel;
      }

      // Only trigger alert after confirmation threshold
      if (alertConfirmationCounter >= ALERT_CONFIRMATION_COUNT)
      {
        handleAlertLevel(currentAlertLevel, flameDetected, gasDetected, gasSensorValue, temperature);
      }
    }
    else if (detectedLevel == NORMAL)
    {
      // Reset to normal/cooldown state
      if (currentAlertLevel != NORMAL && currentAlertLevel != COOLDOWN)
      {
        Serial.println("Alert cleared - entering 5 minute cooldown");
        lastAlertResetTime = currentTime; // Start cooldown timer
        currentAlertLevel = COOLDOWN;
        alertConfirmationCounter = 0;
      }
    }
    else if (detectedLevel == COOLDOWN)
    {
      // Already in cooldown - just update display
      currentAlertLevel = COOLDOWN;
      handleAlertLevel(COOLDOWN, flameDetected, gasDetected, gasSensorValue, temperature);
    }

    // Handle continuous buzzer while alert is active (removed duplicate currentTime declaration)
    if (currentAlertLevel != NORMAL && currentAlertLevel != COOLDOWN)
    {
      // Keep buzzing at regular intervals while alert is active
      if (currentTime - lastBuzzerTime >= BUZZER_REPEAT_INTERVAL)
      {
        int beepCount = getBuzzerBeepCount(currentAlertLevel);
        activateBuzzer(beepCount);
        lastBuzzerTime = currentTime;
      }
    }

    // Update display with current status
    updateDisplay(currentAlertLevel, temperature, humidity, inCooldown, currentTime - lastAlertResetTime);
  }

  // Small delay to prevent overwhelming the system
  delay(100);
}

/*
 * Functions
 */

void getNanoData(String &line, int &flameDetected, int &gasDetected, int &gasSensorValue, float &temperature, float &humidity)
{
  // Non-blocking read - only process available data
  while (NanoSerial.available())
  {
    char c = (char)NanoSerial.read();
    if (c == '\n')
    {
      line.trim();
      if (line.length())
      {
        int eq = line.indexOf('=');
        if (eq > 0)
        {
          String key = line.substring(0, eq);
          String value = line.substring(eq + 1);

          if (key == "flameDetected")
          {
            flameDetected = value.toInt();
            Serial.print("Flame: ");
            Serial.println(flameDetected);
          }
          else if (key == "gasDetected")
          {
            gasDetected = value.toInt();
            Serial.print("Gas: ");
            Serial.println(gasDetected);
          }
          else if (key == "gasSensorValue")
          {
            gasSensorValue = value.toInt();
            Serial.print("Gas Value: ");
            Serial.println(gasSensorValue);
          }
          else if (key == "temperature")
          {
            temperature = (value == "error") ? NAN : value.toFloat();
            Serial.print("Temp: ");
            Serial.println(temperature);
          }
          else if (key == "humidity")
          {
            humidity = (value == "error") ? NAN : value.toFloat();
            Serial.print("Humidity: ");
            Serial.println(humidity);
          }
        }
      }
      line = "";
    }
    else if (c != '\r')
    {
      line += c;
      // Prevent buffer overflow
      if (line.length() > 100)
      {
        line = "";
      }
    }
  }
}

void getGPSData(double &lat, double &lng, double &altitude, double &speed, int &satellites)
{
  // Return cached GPS data (updated continuously in main loop)
  // This function is now non-blocking and uses pre-cached data
  lat = cachedLat;
  lng = cachedLng;
  altitude = cachedAltitude;
  satellites = cachedSatellites;

  // Speed calculation from TinyGPSPlus
  if (gps.speed.isValid())
  {
    speed = gps.speed.kmph();
  }
  else
  {
    speed = 0.0;
  }
}

void initGSM()
{
  Serial.println("Initializing GSM module...");
  delay(3000); // Wait for module to boot

  // Send AT command to check if module is ready
  GSMSerial.println("AT");
  delay(1000);

  // Check for echo
  if (GSMSerial.available())
  {
    String response = GSMSerial.readString();
    Serial.print("GSM Response: ");
    Serial.println(response);
  }

  // Disable echo
  GSMSerial.println("ATE0");
  delay(1000);

  // Set SMS text mode
  GSMSerial.println("AT+CMGF=1");
  delay(1000);

  // Configure character set
  GSMSerial.println("AT+CSCS=\"GSM\"");
  delay(1000);

  // Check signal quality
  GSMSerial.println("AT+CSQ");
  delay(1000);
  if (GSMSerial.available())
  {
    String signal = GSMSerial.readString();
    Serial.print("Signal Quality: ");
    Serial.println(signal);
  }

  Serial.println("GSM module initialized");
}

void sendSMSAlert(String phoneNumber, String message)
{
  // Implement cooldown to prevent SMS spam
  unsigned long currentTime = millis();
  if (currentTime - lastSMSTime < SMS_COOLDOWN)
  {
    Serial.println("SMS cooldown active. Skipping...");
    return;
  }

  Serial.println("Sending SMS alert...");
  Serial.println(message);

  // Set SMS text mode
  GSMSerial.println("AT+CMGF=1");
  delay(1000);

  // Clear any previous responses
  while (GSMSerial.available())
  {
    GSMSerial.read();
  }

  // Set recipient phone number
  GSMSerial.print("AT+CMGS=\"");
  GSMSerial.print(phoneNumber);
  GSMSerial.println("\"");
  delay(1000);

  // Wait for prompt
  String response = "";
  unsigned long timeout = millis();
  while (millis() - timeout < 5000)
  {
    if (GSMSerial.available())
    {
      char c = GSMSerial.read();
      response += c;
      if (response.indexOf(">") >= 0)
      {
        break;
      }
    }
  }

  // Send message content
  GSMSerial.print(message);
  delay(500);

  // Send Ctrl+Z to indicate end of message
  GSMSerial.write(26);
  delay(5000);

  // Read response
  response = "";
  while (GSMSerial.available())
  {
    response += (char)GSMSerial.read();
  }

  Serial.print("SMS Response: ");
  Serial.println(response);

  if (response.indexOf("OK") >= 0)
  {
    Serial.println("SMS sent successfully!");
    lastSMSTime = currentTime;
  }
  else
  {
    Serial.println("SMS send failed!");
  }
}

void activateBuzzer(int beeps)
{
  for (int i = 0; i < beeps; i++)
  {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(200);
    digitalWrite(BUZZER_PIN, LOW);
    delay(200);
  }
}

void handleAlertLevel(AlertLevel level, int flameDetected, int gasDetected, int gasSensorValue, float temperature)
{
  // Only send SMS if level changed or it's a critical alert
  bool shouldSendSMS = (level != previousAlertLevel);
  previousAlertLevel = level;

  switch (level)
  {
  case COOLDOWN:
    // System in cooldown - yellow LED
    setLEDs(LOW, HIGH, LOW);       // Yellow LED
    digitalWrite(BUZZER_PIN, LOW); // No sound during cooldown
    lastBuzzerTime = millis();     // Reset buzzer timer
    break;

  case EMERGENCY_FIRE_GAS:
    Serial.println("!!! EMERGENCY: FIRE + GAS DETECTED !!!");
    setLEDs(LOW, LOW, HIGH); // Red LED

    if (shouldSendSMS)
    {
      String message = buildAlertMessage(level, gasSensorValue, temperature, NAN);
      sendSMSAlert(EMERGENCY_PHONE, message);
    }
    break;

  case FLAME_DETECTED:
    Serial.println("!! WARNING: FLAME DETECTED !!");
    setLEDs(LOW, HIGH, HIGH); // Yellow + Red LED

    if (shouldSendSMS)
    {
      String message = buildAlertMessage(level, gasSensorValue, temperature, NAN);
      sendSMSAlert(EMERGENCY_PHONE, message);
    }
    break;

  case GAS_DETECTED:
    Serial.println("! ALERT: GAS DETECTED !");
    setLEDs(LOW, HIGH, LOW); // Yellow LED

    if (shouldSendSMS)
    {
      String message = buildAlertMessage(level, gasSensorValue, temperature, NAN);
      sendSMSAlert(EMERGENCY_PHONE, message);
    }
    break;

  case TEMPERATURE_WARNING:
    Serial.println("Warning: High temperature detected");
    setLEDs(LOW, HIGH, LOW); // Yellow LED

    if (shouldSendSMS)
    {
      String message = buildAlertMessage(level, gasSensorValue, temperature, NAN);
      sendSMSAlert(EMERGENCY_PHONE, message);
    }
    break;

  case NORMAL:
    setLEDs(HIGH, LOW, LOW); // Green LED
    digitalWrite(BUZZER_PIN, LOW);
    lastBuzzerTime = 0; // Reset buzzer timer
    break;
  }
}

String buildAlertMessage(AlertLevel level, int gasSensorValue, float temperature, float humidity)
{
  String message = "";

  // Get GPS data
  double lat = 0.0, lng = 0.0, altitude = 0.0, speed = 0.0;
  int satellites = 0;
  getGPSData(lat, lng, altitude, speed, satellites);

  switch (level)
  {
  case EMERGENCY_FIRE_GAS:
    message = "EMERGENCY ALERT!\n";
    message += "FIRE AND GAS DETECTED!\n";
    message += "Immediate action required!\n";
    break;

  case FLAME_DETECTED:
    message = "FIRE ALERT!\n";
    message += "Flame detected!\n";
    break;

  case GAS_DETECTED:
    message = "GAS ALERT!\n";
    message += "Gas leak detected!\n";
    message += "Gas level: " + String(gasSensorValue) + "\n";
    break;

  case TEMPERATURE_WARNING:
    message = "TEMPERATURE WARNING!\n";
    message += "High temperature: " + String(temperature, 1) + "C\n";
    break;

  default:
    message = "System Normal\n";
    break;
  }

  // Add environmental data
  if (!isnan(temperature))
  {
    message += "Temp: " + String(temperature, 1) + "C\n";
  }
  if (!isnan(humidity))
  {
    message += "Humidity: " + String(humidity, 1) + "%\n";
  }

  // Add GPS location
  if (lat != 0.0 && lng != 0.0)
  {
    message += "Location:\n";
    message += "Lat: " + String(lat, 6) + "\n";
    message += "Lng: " + String(lng, 6) + "\n";
    message += "https://maps.google.com/?q=" + String(lat, 6) + "," + String(lng, 6);
  }
  else
  {
    message += "GPS: No fix";
  }

  return message;
}

int getBuzzerBeepCount(AlertLevel level)
{
  // Determine number of beeps based on alert level
  switch (level)
  {
  case EMERGENCY_FIRE_GAS:
    return 5; // 5 rapid beeps for emergency
  case FLAME_DETECTED:
    return 3; // 3 beeps for flame
  case GAS_DETECTED:
    return 2; // 2 beeps for gas
  case TEMPERATURE_WARNING:
    return 1; // 1 beep for temperature
  default:
    return 0; // No beep
  }
}

void updateDisplay(AlertLevel level, float temperature, float humidity, bool inCooldown, unsigned long cooldownElapsed)
{
  static unsigned long lastDisplayUpdate = 0;
  unsigned long currentTime = millis();

  // Update display every 2 seconds
  if (currentTime - lastDisplayUpdate > 2000)
  {
    lastDisplayUpdate = currentTime;

    Serial.println("\n--- Status Update ---");
    Serial.print("Alert Level: ");
    switch (level)
    {
    case NORMAL:
      Serial.println("NORMAL");
      break;
    case COOLDOWN:
      Serial.print("COOLDOWN (");
      Serial.print((ALARM_COOLDOWN - cooldownElapsed) / 1000);
      Serial.println("s remaining)");
      break;
    case TEMPERATURE_WARNING:
      Serial.println("TEMP WARNING");
      break;
    case GAS_DETECTED:
      Serial.println("GAS DETECTED");
      break;
    case FLAME_DETECTED:
      Serial.println("FLAME DETECTED");
      break;
    case EMERGENCY_FIRE_GAS:
      Serial.println("EMERGENCY!");
      break;
    }

    if (!isnan(temperature))
    {
      Serial.print("Temperature: ");
      Serial.print(temperature, 1);
      Serial.println("C");
    }

    if (!isnan(humidity))
    {
      Serial.print("Humidity: ");
      Serial.print(humidity, 1);
      Serial.println("%");
    }

    Serial.println("-------------------\n");
  }
}

void setLEDs(uint8_t green, uint8_t yellow, uint8_t red)
{
  digitalWrite(LED_PINS[0], green);
  digitalWrite(LED_PINS[1], yellow);
  digitalWrite(LED_PINS[2], red);
}
