#include "INIR2_CD100.h"

INIR2_CD100::INIR2_CD100(HardwareSerial& serial)
: _serial(&serial) {}

bool INIR2_CD100::sendCommand(const char cmd) {
    _serial->print("[");
    _serial->print(cmd);
    _serial->print("]");
    
    return waitAck();
}

bool INIR2_CD100::waitAck(uint32_t timeout) {
    uint32_t start = millis();
    
    while (millis() - start < timeout)
    {
        if (_serial->available())
        {
            char buf[4];
            _serial->readBytes(buf, 4);

            if (memcmp(buf, "[AK]", 4) == 0) return true;
            if (memcmp(buf, "[NA]", 4) == 0) return false;
        }
    }

    return false; // invalid response
}

bool INIR2_CD100::startup(unsigned long baud) {
    _serial->begin(baud, SERIAL_8N2);
    delay(1000);

    sendCommand(CMD_RESET_SOFTWARE);
    delay(100);

    enterConfig();
    delay(100);
    
    sendCommand(CMD_ON_DEMAND_MODE);
    delay(100);
}

bool INIR2_CD100::enterConfig()
{
    return sendCommand(CMD_ENTER_CONFIG);
}

bool INIR2_CD100::setOnDemandMode()
{
    if (enterConfig()) {
        delay(50);
        return sendCommand(CMD_ON_DEMAND_MODE);
    }
    else
        return false;
}

bool INIR2_CD100::readFrame(uint32_t& ppm) {

    if (_serial->read() != '[') return false;
    
    // TODO: create readFrame fcn for each mode
    // or differentiate here
    uint32_t value = readUint32();
    uint32_t crc   = readUint32();

    if (_serial->read() != ']') return false;

    // TODO: CRC check
    //if (calcCRC(value) != crc) return false;

    ppm = value;
    return true;
}

uint32_t INIR2_CD100::readUint32()
{
    uint32_t value = 0;

    for (int i = 0; i < 4; i++)
    {
        if (!_serial->available()) return 0; // or handle error properly
        value = (value << 8) | _serial->read();
    }

    return value;
}

float INIR2_CD100::readFloat32()
{
    uint32_t raw = readUint32();   // reuse helper

    float value;
    memcpy(&value, &raw, sizeof(float));

    return value;
}

bool INIR2_CD100::readData(uint32_t& ppm) {
    return readFrame(ppm);  // if else depending on current mode
}

INIR2_CD100::SensorData INIR2_CD100::getSensorData() const
{
    return _data;
}