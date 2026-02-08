#include "OLEDHandler.h"

OLEDHandler::OLEDHandler() : display(4) {
    gpsInitSuccess = false;
    radioInitSuccess = false;
    currentMode = DISPLAY_INIT;
}

bool OLEDHandler::begin() {
    // Initialize I2C with custom pins
    Wire.begin(OLED_SDA, OLED_SCL);
    
    // Initialize the display
    display.begin(SH1106_SWITCHCAPVCC, OLED_ADDRESS);
    
    // Set display rotation for vertical orientation
    display.setRotation(1); // 90 degrees clockwise rotation
    
    Serial.println(F("OLED initialization success!"));
    
    // Clear display and show initial screen
    display.clearDisplay();
    displayInitScreen();
    
    return true;
}

void OLEDHandler::setInitStatus(bool gpsOk, bool radioOk) {
    gpsInitSuccess = gpsOk;
    radioInitSuccess = radioOk;

    Serial.println("Initialization Status:");
    Serial.print("GPS: ");
    Serial.println(gpsOk ? "OK" : "FAIL");
    Serial.print("Radio: ");
    Serial.println(radioOk ? "OK" : "FAIL");

    
    if (gpsOk && radioOk) {
        currentMode = DISPLAY_WAITING_DATA;
    }
}

void OLEDHandler::update(const CombinedTelemetry& telemetry, const GPSInfo& groundStation, const relativePosition* relPos, int batteryPercent) {
    // Check if we have new data
    if (telemetry.radio.packetReceived && telemetry.gps.valid) {
        currentMode = DISPLAY_TRACKING_DATA;
    }

    //Serial.println(currentMode);
    
    // Update display based on mode

    switch (currentMode) {
        case DISPLAY_INIT:
            displayInitScreen();
            break;
            
        case DISPLAY_WAITING_DATA:
            displayWaitingScreen(groundStation, batteryPercent);
            break;
            
        case DISPLAY_TRACKING_DATA:
            //Serial.println(currentMode);
            if(telemetry.radio.packetReceived && telemetry.gps.valid) {
                //Serial.println("Displaying tracking data...");
                displayTrackingScreen(telemetry, groundStation, relPos, batteryPercent);
            }
            break;
    }
}

void OLEDHandler::displayInitScreen() {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(WHITE);
    
    // Title
    display.setCursor(0, 0);
    display.println(F("JUNO GS"));
    
    // Initialization status
    display.setCursor(0, 15);
    display.print(F("GPS: "));
    display.print(gpsInitSuccess ? F("OK") : F("FAIL"));
    display.setCursor(0,25);
    display.print(F("RAD: "));
    display.println(radioInitSuccess ? F("OK") : F("FAIL"));

    display.setCursor(0, 35);
    display.print(F("SW: 0x"));
    display.print(LORA_SYNC_WORD, HEX);
    display.setCursor(0, 45);
    display.print(F("FQ: "));
    display.print(LORA_FREQUENCY, 1);
    
    display.display();
}

void OLEDHandler::displayWaitingScreen(const GPSInfo& gpsInfo, int batteryPercent) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(WHITE);
    
    // Header
    display.setCursor(0, 0);
    display.println(F("WAITING"));
    
    // LoRa config - fit more on each line
    display.setCursor(0, 15);
    display.print(LORA_FREQUENCY, 1);
    display.print(F("MHz"));
    display.setCursor(0, 25);
    display.print(F("SF:"));
    display.print(LORA_SPREADING_FACTOR);
    display.setCursor(0, 35);
    display.print(F("SW:0x"));
    display.println(LORA_SYNC_WORD, HEX);
    
    display.setCursor(0, 45);
    display.print(F("BW:"));
    display.print(LORA_BANDWIDTH, 0);
    
    // Ground station GPS status
    display.setCursor(0, 65);
    display.print(getFixTypeString(gpsInfo.fixType));
    display.print(F(", G: "));
    display.print(gpsInfo.satsInView);
    display.setCursor(0, 75);
    display.print(F("PDOP: "));
    display.println(gpsInfo.pdop, 1);

    display.setCursor(0, 90);
    display.print(gpsInfo.pos.latitude, 1);
    display.print(F(","));
    display.print(gpsInfo.pos.longitude, 1);

    display.setCursor(0, 105);
    display.print(millis() / 1000);

    display.setCursor(0, 115);
    display.print(F("Bat: "));
    display.print(batteryPercent);
    display.print(F("%"));

    display.display();
}

void OLEDHandler::displayTrackingScreen(const CombinedTelemetry& telemetry, const GPSInfo& groundStation, const relativePosition* relPos, int batteryPercent) {
    //Serial.println("Displaying tracking data...");

    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(WHITE);
    
    // Calculate data age
    double dataAge = telemetry.timestamp / 1000.0;
    
    // Header with data age
    display.setCursor(0, 0);
    display.print(dataAge, 0);
    display.print(F("s"));
    display.setCursor(0, 10);
    display.print(F("G:"));
    display.print(groundStation.satsInView);
    display.print(F(" T:"));
    display.println(telemetry.gps.satellitesInView);
    
    // Target coordinates (more compact)
    display.setCursor(0, 20);
    display.println(telemetry.gps.latitude, 5);
    
    display.setCursor(0, 30);
    display.println(telemetry.gps.longitude, 5);
    //extra space reserved for coords
    
    // Distance, bearing, and altitude on one line
    display.setCursor(0, 45);

    if(relPos == nullptr) {
        display.print(F("No relative position"));
    } else {
        if (relPos->distance < 1000) {
            display.print(relPos->distance, 0);
            display.print(F("m"));
        } else {
            display.print(relPos->distance / 1000.0, 1);
            display.print(F("km"));
        }

        display.setCursor(0, 55);
        display.print(relPos->bearing, 0);
        display.print(F(" deg"));
    }

    display.setCursor(0, 65);
    display.print(F("Alt:"));
    display.print(telemetry.gps.altitude, 0);
    display.println(F("m"));
    
    display.setCursor(0, 75);
    display.print(F("RSSI:"));
    display.print(telemetry.radio.rssi, 0);
    display.setCursor(0, 85);
    display.print(F("SNR:"));
    display.print(telemetry.radio.snr, 1);
    
    // Signal strength indicator
    //drawSignalBars(0, 110, telemetry.radio.rssi);

    display.setCursor(0, 95);
    display.print(F("Fix: "));
    display.print(getFixTypeString(telemetry.gps.fixType));

    display.setCursor(0, 105);
    display.print(F("T: "));
    display.print(telemetry.gps.voltage, 2);
    display.print(F("V"));

    display.setCursor(0, 115);
    display.print(F("G: "));
    display.print(batteryPercent);
    display.print(F("%"));

    display.display();
}

void OLEDHandler::drawSignalBars(int x, int y, float rssi) {
    // Convert RSSI to signal strength (0-4 bars)
    int bars = 0;
    if (rssi > -60) bars = 4;
    else if (rssi > -70) bars = 3;
    else if (rssi > -80) bars = 2;
    else if (rssi > -100) bars = 1;
    
    // Draw signal bars (smaller for vertical layout)
    for (int i = 0; i < 4; i++) {
        int barHeight = (i + 1) * 1.5;
        if (i < bars) {
            display.fillRect(x + i * 2, y + 6 - barHeight, 1, barHeight, WHITE);
        } else {
            display.drawRect(x + i * 2, y + 6 - barHeight, 1, barHeight, WHITE);
        }
    }
}

String OLEDHandler::formatCoordinate(double coord, bool isLatitude) {
    // Convert to degrees, minutes format for display
    double absCoord = abs(coord);
    int degrees = (int)absCoord;
    double minutes = (absCoord - degrees) * 60.0;
    
    String result = String(degrees) + "°" + String(minutes, 2) + "'";
    
    if (isLatitude) {
        result += (coord >= 0) ? "N" : "S";
    } else {
        result += (coord >= 0) ? "E" : "W";
    }
    
    return result;
}

String OLEDHandler::getFixTypeString(int fixType) {
    switch (fixType) {
        case 0: return F("No");
        case 1: return F("DR");
        case 2: return F("2D");
        case 3: return F("3D");
        case 4: return F("DR+");
        case 5: return F("TM");
        default: return F("Unk");
    }
}

void OLEDHandler::showError(const String& message) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(WHITE);
    
    display.setCursor(10, 30);
    display.println(F("ERROR"));
    
    display.setCursor(0, 45);
    display.println(message);
    
    display.display();
}