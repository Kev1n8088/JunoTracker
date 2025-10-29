#ifndef GPSHANDLER_H
#define GPSHANDLER_H

#include <Arduino.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
#include "Constants.h"

typedef struct position{
    double latitude;
    double longitude;
    double altitude;
}position;

typedef struct relativePosition{
    float bearing;
    float distance;
    float altitude;
}relativePosition;

typedef struct GPSInfo{
    int fixType; //"No-Fix", "3D-Fix", "DGPS-Fix", "GPS-PPS", (-1 No GPS)" 
    position pos;
    int satsInView;
    float pdop;
    float error2D;
}  GPSInfo;

class GPSHandler {
public:
    GPSHandler();
    void begin();
    void update();
    GPSInfo getPosition();

    relativePosition getRelativePosition(position* current, position* target);


private:
    SFE_UBLOX_GNSS GNSS;
    GPSInfo gpsInfo;
};

#endif // GPSHANDLER_H