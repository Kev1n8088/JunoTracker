#ifndef OLEDHANDLER_H
#define OLEDHANDLER_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH1106.h>
#include "Constants.h"
#include "RadioHandler.h"
#include "GPSHandler.h"

enum DisplayMode {
    DISPLAY_INIT,
    DISPLAY_WAITING_DATA,
    DISPLAY_TRACKING_DATA
};

class OLEDHandler {
public:
    OLEDHandler();
    bool begin();
    void setInitStatus(bool gpsOk, bool radioOk);
    void update(const CombinedTelemetry& telemetry, const GPSInfo& groundStation, const relativePosition* relPos = nullptr, int batteryPercent = 0);
    void showError(const String& message);

private:
    Adafruit_SH1106 display;
    bool gpsInitSuccess;
    bool radioInitSuccess;
    DisplayMode currentMode;
    
    void displayInitScreen();
    void displayWaitingScreen(const GPSInfo& gpsInfo, int batteryPercent);
    void displayTrackingScreen(const CombinedTelemetry& telemetry, const GPSInfo& groundStation, const relativePosition* relPos, int batteryPercent);
    void drawSignalBars(int x, int y, float rssi);
    String formatCoordinate(double coord, bool isLatitude);
    String getFixTypeString(int fixType);
};

#endif // OLEDHANDLER_H