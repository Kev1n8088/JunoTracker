#ifndef RADIOHANDLER_H
#define RADIOHANDLER_H

#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>
#include "Constants.h"

struct RadioInfo {
    float rssi;
    float snr;
    bool packetReceived;
    uint8_t lastPacket[11];
};

struct TelemetryData {
    double latitude;   // In degrees (converted from raw * 1e-7)
    double longitude;  // In degrees (converted from raw * 1e-7)
    double altitude;   // In meters (converted from raw * 1e-3)
    int satellitesInView;
    int fixType;
    bool valid;
    float voltage;
};

struct CombinedTelemetry {
    TelemetryData gps;
    RadioInfo radio;
    long timestamp;
};

class RadioHandler {
public:
    RadioHandler();
    bool begin();
    CombinedTelemetry update();
    void startReceive();

private:
    TelemetryData parsePacket(uint8_t* packet, size_t length);
    int32_t unpackInt24(const uint8_t* buffer);
};

#endif // RADIOHANDLER_H
