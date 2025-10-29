#include <Arduino.h>
#include <SparkFun_u-blox_GNSS_Arduino_Library.h>
#include <RadioLib.h>


SX1262 radio = new Module(1, 17, 14, 16); 
#define TR_SW_PIN 13


int transmissionState = RADIOLIB_ERR_NONE;
volatile bool operationDone = false;

void setFlag(void) {
  // we sent or received a packet, set the flag
  operationDone = true;
}

// Create GNSS object
SFE_UBLOX_GNSS myGNSS;

// Timer for 1-second polling interval
unsigned long lastGPSRead = 0;
const unsigned long GPS_INTERVAL = 1000; 
int mode = 0; // 0 is tracker mode, 1 is receiver mode

void setup() {
  // Initialize Serial for debug output
  pinMode(TR_SW_PIN, OUTPUT);
  Serial.begin(115200);

  delay(3000);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.println(F("SX1262 + u-blox M10S Tracker/Receiver"));


  int state = radio.begin(912.8, 62.5, 10, 8, 0x28, 22);
  if (state == RADIOLIB_ERR_NONE) {
    Serial.println(F("radio success!"));
  } else {
    while (true) { delay(100); Serial.print(F("failed, code "));
    Serial.println(state);}
  }

  
  radio.setDio1Action(setFlag);
  radio.autoLDRO();
  radio.setCRC(1);

  // Initialize Serial1 for GPS communication
  Serial1.begin(9600); //default for M10S
  
  // Connect to the u-blox module using Serial1
  if (myGNSS.begin(Serial1) == false) {
    mode = 1; // Switch to receiver mode if tracker mode fails
  }
  
  Serial.println(F("u-blox GNSS detected!"));

  // Configure the GNSS module
  myGNSS.setUART1Output(COM_TYPE_UBX); // Set UART1 to output UBX only (turn off NMEA noise)
  myGNSS.setNavigationFrequency(1);    // Produce one solution per second
  myGNSS.setAutoPVT(true);             //enable automatic PVT messages
  
  myGNSS.saveConfiguration();


  if(mode == 0){
    digitalWrite(TR_SW_PIN, LOW); // Set to transmit mode
    transmissionState = radio.startTransmit("TX OUT");
  }else{
    digitalWrite(TR_SW_PIN, HIGH); // Set to receive mode
    state = radio.startReceive();
    if (state == RADIOLIB_ERR_NONE) {
      Serial.println(F("success!"));
    } else {
      Serial.print(F("failed, code "));
      Serial.println(state);
      while (true) { delay(10); }
    }
  }
  
  pinMode(PD3, OUTPUT);
  digitalWrite(PD3, HIGH); // Power the voltage divider for battery measurement
}

void packInt24(int32_t value, uint8_t* buffer) {
  buffer[0] = (value >> 16) & 0xFF;  // Most significant byte
  buffer[1] = (value >> 8) & 0xFF;   // Middle byte
  buffer[2] = value & 0xFF;          // Least significant byte
}

union packedData{
  struct {
    char type;               // 'T' for tracker
    uint8_t latitude[3];    // 24 bits for latitude
    uint8_t longitude[3];   // 24 bits for longitude
    uint16_t altitude;
    uint8_t satFixPacked; 
    uint8_t batteryVoltage;
  } __attribute__((packed)) fields;
  uint8_t bytes[11]; // Total size: 1 + 3 + 3 + 2 + 1 = 10 bytes
};

void trackerLoop(){
  

  if (millis() - lastGPSRead >= GPS_INTERVAL) {
  lastGPSRead = millis();

  packedData packet;

  
  int voltageValue = analogRead(PD4);
  
    if (myGNSS.getPVT()) {
      digitalWrite(LED_BUILTIN, LED_BUILTIN_ACTIVE);
      // Get latitude (degrees * 10^-7)
      int32_t latitude = myGNSS.getLatitude();
      latitude = latitude / 200; // Scale down to fit in packet, 10^-5 precision, meter level
      
      // Get longitude (degrees * 10^-7) 
      int32_t longitude = myGNSS.getLongitude();
      longitude = longitude / 200; // Scale down to fit in packet, 10^-5 precision, meter level
      Serial.println(longitude);
      
      long altitude = myGNSS.getAltitude();
      uint16_t scaledAltitude = max(0, altitude / 1000); // Scale down to fit in packet, meter level

      uint8_t satellitesInView = myGNSS.getSIV();
      if (satellitesInView > 32) satellitesInView = 32;
      
      // Get fix type and clamp to valid range (0-3)
      uint8_t fixType = myGNSS.getFixType();
      switch (fixType){
        case 0:
          fixType = 0;
          break;
        case 5: // time only
        case 1: // dead reckoning, both these won't really happen tracker use case
          fixType = 1;
          break;
        case 2: // 2D fix
          fixType = 2;
          break;
        case 3: // 3D fix 
        case 4: // GNSS + dead reckoning
          fixType = 3;
          break;
      }
      
      // Pack satellites (bits 7-2) and fix type (bits 1-0) into single uint8
      packet.fields.satFixPacked = (satellitesInView << 2) | (fixType & 0x03);

      packInt24(latitude, packet.fields.latitude);
      packInt24(longitude, packet.fields.longitude);
      packet.fields.altitude = scaledAltitude;
      packet.fields.type = 'T';
      packet.fields.batteryVoltage = (voltageValue / 16);

      radio.startTransmit(packet.bytes, sizeof(packet.bytes));

      for (int i = 0; i < 11; i++) {
        Serial.print(packet.bytes[i], HEX);
        Serial.print(" ");
      }

      delay(100);
      digitalWrite(LED_BUILTIN, !LED_BUILTIN_ACTIVE);
      
    }
  }

  delay(50);
  myGNSS.getPVT(); // Just to keep the buffer clear


}

void receiverLoop(){
   if(operationDone) {
    // reset flag
    operationDone = false;
    String str;
    int state = radio.readData(str);

    if (state == RADIOLIB_ERR_NONE) {
      // packet was successfully received
      Serial.print(F("Received: "));
      Serial.println(str);

      Serial.print(F("RSSI: "));
      Serial.print(radio.getRSSI());
      Serial.print(F(" dBm, SNR: "));
      Serial.print(radio.getSNR());
      Serial.println(F(" dB"));
    } else {
      Serial.print(F("failed, code "));
      Serial.println(state);
    }
    state = radio.startReceive();

   }

   delay(10);


}

void loop() {
  // Check if it's time to read GPS data (every 3 seconds)
  if(mode == 0){
    trackerLoop();
  }
  else{
    receiverLoop();
  }
}
