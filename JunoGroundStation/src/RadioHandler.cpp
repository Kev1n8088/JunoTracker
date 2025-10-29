#include "RadioHandler.h"
SX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BSY);  
static volatile bool operationDone;

RadioHandler::RadioHandler(){
}

static void setFlag(void) {
    operationDone = true;

    Serial.println(F("Packet received interrupt triggered"));
}

bool RadioHandler::begin() {
    // Configure custom SPI for LoRa
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI);

    // Initialize radio with 915 MHz, 125 kHz bandwidth, SF11, CR 4/8, sync word 0x28, power 22 dBm
    int state = radio.begin(LORA_FREQUENCY, LORA_BANDWIDTH, LORA_SPREADING_FACTOR, LORA_CODING_RATE, LORA_SYNC_WORD, LORA_TX_POWER);
    
    if (state != RADIOLIB_ERR_NONE) {
        Serial.print(F("Radio initialization failed, code: "));
        Serial.println(state);
        return false;
    }
    
    Serial.println(F("Radio initialization success!"));
    // Set received interrupt
    radio.setPacketReceivedAction(setFlag);
    radio.autoLDRO(); // Enable Low Data Rate Optimization
    radio.setCRC(1);
    // Start receiving
    startReceive();
    
    return true;
}

void RadioHandler::startReceive() {
    int state = radio.startReceive();
    if (state != RADIOLIB_ERR_NONE) {
        Serial.print(F("Start receive failed, code: "));
        Serial.println(state);
    }
}

// Helper function to unpack 24-bit signed integers
int32_t RadioHandler::unpackInt24(const uint8_t* buffer) {
    int32_t value = ((int32_t)buffer[0] << 16) | ((int32_t)buffer[1] << 8) | buffer[2];
    // Sign extend if negative (check bit 23)
    if (value & 0x800000) {
        value |= 0xFF000000;
    }
    return value;
}

TelemetryData RadioHandler::parsePacket(uint8_t* packet, size_t length) {
    TelemetryData data = {};
    data.valid = false;
    
    // New binary format: 10 bytes total
    // [0] = type ('T'), [1-3] = lat (24-bit), [4-6] = lon (24-bit), 
    // [7-8] = altitude (16-bit), [9] = satellites<<2 | fixType

    if (length != 11 || packet[0] != 'T') {
        Serial.print(F("Invalid binary packet format or size. Length: "));
        Serial.print(length);
        Serial.print(F(", First byte: "));
        Serial.println((char)packet[0]);
        return data;
    }
    
    // Convert String to byte array for binary parsing
    
    // Unpack latitude (24-bit signed, scaled by 10^-5)
    int32_t rawLat = unpackInt24(&packet[1]);
    data.latitude = rawLat * 2e-5;  // Convert to degrees (was scaled by /100 from 10^-7)

    // Unpack longitude (24-bit signed, scaled by 10^-5)
    int32_t rawLon = unpackInt24(&packet[4]);
    data.longitude = rawLon * 2e-5;  // Convert to degrees (was scaled by /100 from 10^-7)
    
    // Unpack altitude (16-bit unsigned, in meters)
    uint16_t rawAlt = ((uint16_t)packet[8] << 8) | packet[7];
    data.altitude = rawAlt; 

    // Unpack satellites and fix type from packed byte
    uint8_t satFixPacked = packet[9];
    data.satellitesInView = (satFixPacked >> 2) & 0x3F;  // Upper 6 bits (0-63 satellites)
    data.fixType = satFixPacked & 0x03;  // Lower 2 bits (0-3 fix types)

    // Unpack voltage (0-255, 0 to 5.0)
    uint16_t rawVolt = packet[10];
    data.voltage = rawVolt / 255.0 * 5.0;  // Scale to 0-5.0V

    data.valid = true;
    
    // Serial.print(F("Binary packet parsed - Lat: "));
    // Serial.print(data.latitude, 7);
    // Serial.print(F(" Lon: "));
    // Serial.print(data.longitude, 7);
    // Serial.print(F(" Alt: "));
    // Serial.print(data.altitude, 1);
    // Serial.print(F(" Sats: "));
    // Serial.print(data.satellitesInView);
    // Serial.print(F(" Fix: "));
    // Serial.print(data.fixType);
    // Serial.print(F(" Volt: "));
    // Serial.print(data.voltage, 2);
    
    return data;
}

CombinedTelemetry RadioHandler::update() {
    CombinedTelemetry combined = {};
    
    // Initialize radio info
    combined.radio.packetReceived = false;
    combined.radio.rssi = 0.0;
    combined.radio.snr = 0.0;
    combined.timestamp = 0;

    for (size_t i = 0; i < sizeof(combined.radio.lastPacket); i++) {
        combined.radio.lastPacket[i] = 0;
    }
    
    // Initialize GPS data as invalid
    combined.gps.valid = false;
    
    if (operationDone) {
        Serial.println(F("Processing received packet..."));
        operationDone = false;
        
        int state = radio.readData(combined.radio.lastPacket, sizeof(combined.radio.lastPacket));

        if (state == RADIOLIB_ERR_NONE) {
            // Packet successfully received
            combined.radio.packetReceived = true;
            combined.radio.rssi = radio.getRSSI();
            combined.radio.snr = radio.getSNR();
            combined.timestamp = millis();
            
            // Parse GPS data from packet (RadioLib stores actual length in getPacketLength)
            size_t packetLength = radio.getPacketLength();
            combined.gps = parsePacket(combined.radio.lastPacket, packetLength);

            // Serial.print(F("Received: "));
            // Serial.println((char*)combined.radio.lastPacket);
            // Serial.print(F("RSSI: "));
            // Serial.print(combined.radio.rssi);
            // Serial.print(F(" dBm, SNR: "));
            // Serial.print(combined.radio.snr);
            // Serial.println(F(" dB"));
            
            if (combined.gps.valid) {
                // Serial.println(F("GPS data parsed successfully"));
                // Serial.print(F("Lat: "));
                // Serial.print(combined.gps.latitude, 5);
                // Serial.print(F(", Lon: "));
                // Serial.print(combined.gps.longitude, 5);
                // Serial.print(F(", Alt: "));
                // Serial.print(combined.gps.altitude, 1);
                // Serial.print(F(", Sats: "));
                // Serial.print(combined.gps.satellitesInView);
                // Serial.print(F(", Fix: "));
                // Serial.println(combined.gps.fixType);
            }
        } else {
            Serial.print(F("Receive failed, code: "));
            Serial.println(state);
        }
        
        // Restart receiving
        startReceive();
    }
    
    return combined;
}