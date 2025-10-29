#include <GPSHandler.h>

GPSHandler::GPSHandler() {

    gpsInfo.fixType = -1;
    gpsInfo.pos.latitude = 0.0;
    gpsInfo.pos.longitude = 0.0;
    gpsInfo.pos.altitude = 0.0;
    gpsInfo.satsInView = 0;
    gpsInfo.pdop = 0.0;
    gpsInfo.error2D = 0.0;
}

void GPSHandler::begin() {
    // Initialize GPS module
    if(GNSS.begin(SerialGPS)){
        GNSS.setUART1Output(COM_TYPE_UBX); // Set UART1 to output UBX only (turn off NMEA noise)
        GNSS.setNavigationFrequency(1);    // Produce one solution per second
        GNSS.setAutoPVT(true);             //enable automatic PVT messages

        GNSS.saveConfiguration();
        gpsInfo.fixType = 0;

    }else{
        gpsInfo.fixType = -1;
    }
}

void GPSHandler::update(){
    if(gpsInfo.fixType == -1){
        return;
    }
    if(GNSS.getPVT()){
        gpsInfo.satsInView = GNSS.getSIV();
        gpsInfo.fixType = GNSS.getFixType();
        gpsInfo.pos.latitude = GNSS.getLatitude() * 1e-7; //convert to degrees
        gpsInfo.pos.longitude = GNSS.getLongitude() * 1e-7; //convert to degrees
        gpsInfo.pos.altitude = GNSS.getAltitude() * 1e-3; //convert mm to m
        gpsInfo.pdop = GNSS.getPDOP() * 1e-2; //convert to meters
        gpsInfo.error2D = GNSS.getHorizontalAccuracy() * 1e-4;

    }
}

GPSInfo GPSHandler::getPosition(){
    return gpsInfo;
}

relativePosition GPSHandler::getRelativePosition(position* current, position* target){
    relativePosition relPos;

    double lat1 = current->latitude * DEG_TO_RAD;
    double lon1 = current->longitude * DEG_TO_RAD;
    double lat2 = target->latitude * DEG_TO_RAD;
    double lon2 = target->longitude * DEG_TO_RAD;

    double dLon = lon2 - lon1;
    double dLat = lat2 - lat1;

    // Haversine formula
    double a = sin(dLat/2) * sin(dLat/2) +
               cos(lat1) * cos(lat2) *
               sin(dLon/2) * sin(dLon/2);
    double c = 2 * atan2(sqrt(a), sqrt(1-a));
    double R = 6371000; // Radius of Earth in meters
    relPos.distance = R * c;

    // Bearing calculation
    double y = sin(dLon) * cos(lat2);
    double x = cos(lat1) * sin(lat2) -
               sin(lat1) * cos(lat2) * cos(dLon);
    relPos.bearing = atan2(y, x) * RAD_TO_DEG;
    if(relPos.bearing < 0){
        relPos.bearing += 360.0;
    }

    relPos.altitude = target->altitude - current->altitude;

    return relPos;
}