#ifndef CONSTANTS_H
#define CONSTANTS_H

#include <math.h>

// GPS Serial
#define SerialGPS Serial1

// LoRa SPI Pin Definitions
#define LORA_SCK 12
#define LORA_MISO 13
#define LORA_MOSI 11
#define LORA_CS 10
#define LORA_RST 5
#define LORA_DIO1 1
#define LORA_BSY 4

// LoRa Configuration Parameters
#define LORA_FREQUENCY 912.8
#define LORA_BANDWIDTH 62.5
#define LORA_SPREADING_FACTOR 10
#define LORA_CODING_RATE 8
#define LORA_SYNC_WORD 0x28
#define LORA_TX_POWER 22

// OLED I2C Pin Definitions
#define OLED_SDA 17
#define OLED_SCL 18
#define OLED_ADDRESS 0x3C

#define GPS_TX_PIN 8
#define GPS_RX_PIN 9

// Math constants for GPS calculations
#define DEG_TO_RAD (M_PI / 180.0)
#define RAD_TO_DEG (180.0 / M_PI)

#define PMU_WIRE_PORT  Wire1
#define PMU_IRQ                     35

#define I2C1_SDA                    (42)
#define I2C1_SCL                    (41)



#endif // CONSTANTS_H