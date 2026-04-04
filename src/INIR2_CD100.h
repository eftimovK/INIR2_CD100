#ifndef INIR2_CD100_H
#define INIR2_CD100_H

#include <Arduino.h>
#include "INIR2_CD100_Commands.h"

class INIR2_CD100
{
public:
    INIR2_CD100(HardwareSerial& serial);

    bool startup(unsigned long baud);
    bool setOnDemandMode();
    
    bool readData(uint32_t& ppm);
    
    private:
    HardwareSerial* _serial;
    
    bool enterConfig();
    bool sendCommand(const char cmd);
    bool waitAck(uint32_t timeout = 2500);
    bool readFrame(uint32_t& ppm);
    uint32_t readUint32();
    float readFloat32();
};

#endif