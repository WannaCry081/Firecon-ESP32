#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>
#include "constants.h"

/*
 * Alarm states
 */
enum AlarmState : uint8_t
{
  STATE_NORMAL = 0,
  STATE_LOW = 1,
  STATE_MEDIUM = 2,
  STATE_HIGH = 3
};

/*
 * Pin assignments
 */

// Flame sensors (active LOW)
const uint8_t FLAME_1 = 25;
const uint8_t FLAME_2 = 26;
const uint8_t FLAME_3 = 27;
const uint8_t FLAME_4 = 32;

// DHT11
const uint8_t DHT_PIN = 33;
#define DHT_TYPE DHT11

// MQ6 gas sensor (analog)
const uint8_t MQ6_AO = 34;

// Output LEDs
const uint8_t LED_RED = 18;
const uint8_t LED_YELLOW = 19;
const uint8_t LED_GREEN = 21;

// Buzzer
const uint8_t BUZZER_PIN = 22;

// GPS (NEO-6M) UART
const uint8_t GPS_RX_PIN = 13;
const uint8_t GPS_TX_PIN = 14;
const uint32_t GPS_BAUD = 9600;

// SIM800L v2 UART
const uint8_t SIM800_RX_PIN = 16;
const uint8_t SIM800_TX_PIN = 17;
const uint32_t SIM800_BAUD = 9600;

#endif
