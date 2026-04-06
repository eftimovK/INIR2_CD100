#include "INIR2_CD100.h"

INIR2_CD100::INIR2_CD100(HardwareSerial& serial)
: _serial(&serial) {}

bool INIR2_CD100::sendCommand(const char cmd) {
    _serial->print("[");
    _serial->print(cmd);
    _serial->print("]");
    
    return waitAck();
}

bool INIR2_CD100::waitAck() {
    uint32_t ackBytes;
    if (!readUint32(ackBytes)) return false;

    return (ackBytes == AK);
}

bool INIR2_CD100::startup(unsigned long baud) {
    _serial->begin(baud, SERIAL_8N2);
    delay(1000);

    enterConfig();
    delay(50);

    readSettings();
    delay(50);
    
    sendCommand(CMD_ENGINEERING_MODE);
    delay(50);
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
    uint32_t value;
    if (!readUint32(value)) return false;
    uint32_t crc;
    if (!readUint32(crc)) return false;

    if (_serial->read() != ']') return false;

    // TODO: CRC check
    //if (calcCRC(value) != crc) return false;

    ppm = value;
    return true;
}

bool INIR2_CD100::readUint32(uint32_t& value, uint32_t timeout)
{
    uint8_t buffer[4];

    _serial->setTimeout(timeout);
    size_t n = _serial->readBytes(buffer, 4);

    if (n != 4) return false;

    value = ((uint32_t)buffer[0] << 24) |
            ((uint32_t)buffer[1] << 16) |
            ((uint32_t)buffer[2] << 8)  |
            ((uint32_t)buffer[3]);

    log[idxLog++] = "readUint32 success";
    return true;
}

bool INIR2_CD100::readData(uint32_t& ppm) {
    return readFrame(ppm);  // if else depending on current mode
}

bool INIR2_CD100::writeSettings(const Settings& userSettings) {

}

bool INIR2_CD100::readSettings() {
    Settings tempSettings;

    _serial->print("[");
    _serial->print(CMD_READ_SETTINGS);
    _serial->print("]");

    // first read starting character [
    uint32_t temp;
    if (!readUint32(temp) || temp != START_CHAR) return false;
    log[idxLog++] = "read start char [";

    if (!readSettingsValues(tempSettings)) return false;
    log[idxLog++] = "read settings values";
    
    if (!readUint32(temp) || temp != END_CHAR) return false;
    log[idxLog++] = "read end char ]";
    
    if (!waitAck()) return false;
    log[idxLog++] = "readSettings final AK";
    
    // TODO: perform crc
    
    _settings = tempSettings; // if everything successfull, overwrite settings
    return true;
}
bool INIR2_CD100::readSettingsValues(Settings& tempSettings) {
    
        uint32_t temp;

        if (!readUint32(temp)) return false;
        tempSettings.sensor_type = temp*1;

        if (!readUint32(temp)) return false;
        tempSettings.gas_type = temp*1;

        if (!readUint32(temp)) return false;
        tempSettings.conc_range = temp*multiplier_conc;
    
        // ...  add all other setings
        
        return true;
}

INIR2_CD100::SensorData INIR2_CD100::getSensorData() const {
    return _data;
}
INIR2_CD100::Settings INIR2_CD100::getSensorSettings() const {
    return _settings;
}