#include "INIR2_CD100.h"

INIR2_CD100::INIR2_CD100(HardwareSerial& serial, Stream* debugSerial)
: _serial(&serial),
  _debug(debugSerial)
  {}


/*
 ********************************
 *       SENDING & WRITING 
 ********************************
*/

bool INIR2_CD100::sendCommand(const char cmd) {
    _serial->print("[");
    _serial->print(cmd);
    _serial->print("]");
    
    return waitAck();
}

bool INIR2_CD100::waitAck(uint32_t timeout) {
    
    // we wait for the [AK] (similar to waitForStartChar)
    // in case we are receiving remaining data (e.g. in normal mode)
    // after having sent a cmd (like [C] to stop)
    // that expects [AK] back

    unsigned long start = millis();
    char buffer[9] = {0};
    uint8_t bufferIdx = 0;

    while (millis() - start < timeout) {
        while (_serial->available()) {

            char c = _serial->read();
            buffer[bufferIdx++] = c;

            if (bufferIdx == 8) // read full hex code (8 bytes) 
            {
                uint32_t ackBytes = strtoul(buffer, nullptr, 16);
                
                //log[idxLog++] = "AKbuf= " + String(ackBytes);
                
                if (ackBytes == AK) { 
                    return skipCRLF(); 
                }
                else if (ackBytes == NA) { 
                    skipCRLF(); 
                    return false; 
                }
                else {  // shift to left for new byte to come
                    for (int i = 0; i < bufferIdx-1; i++) {
                        buffer[i] = buffer[i+1];
                    }
                    bufferIdx--;
                }
            }
        }
    }
    //log[idxLog++]="AK or NA not found (timeout)";
    return false;
}

bool INIR2_CD100::startup() {
    _serial->begin(38400, SERIAL_8N2);
    delay(1000);

    if (!enterConfig()) return false;
    delay(50);

    if (!readSettings()) return false;
    delay(50);
    
    if (!setEngineeringMode()) return false;
    delay(50);

    return true;
}

bool INIR2_CD100::writeSettings(const Settings& userSettings) { // TODO: implement fcn

}

/*
 ********************************
 *           MODES 
 ********************************
*/

bool INIR2_CD100::enterConfig()
{
    if (!sendCommand(CMD_ENTER_CONFIG)) return false;

    sensorStatus = STATUS_CONFIG_MODE;
    return true;
}

bool INIR2_CD100::softReset()
{
    if (!sendCommand(CMD_RESET_SOFTWARE)) return false;

    return true;
}

bool INIR2_CD100::setNormalMode()
{
    if (enterConfig()) {
        delay(50);
        if (!sendCommand(CMD_NORMAL_MODE)) return false;

        sensorStatus = STATUS_NORMAL_MODE;
        return true;
    }
    else
        return false;
}

bool INIR2_CD100::setEngineeringMode()
{
    if (enterConfig()) {
        delay(50);
        if (!sendCommand(CMD_ENGINEERING_MODE)) return false;

        sensorStatus = STATUS_ENGINEERING_MODE;
        return true;
    }
    else
        return false;
}

bool INIR2_CD100::setOnDemandMode()
{
    if (enterConfig()) {
        delay(50);
        if(!sendCommand(CMD_ON_DEMAND_MODE)) return false;

        sensorStatus = STATUS_ON_DEMAND_MODE;
        return true;
    }
    else
        return false;
}

/*
 ********************************
 *           READOUT 
 ********************************
*/

// TODO: fix problem of not updating to the latest values (case: updateRate < sensorRate)
// maybe not an issue, since the ard. buffer is small (64 bytes?), it contains the latest 2-3 cycles
bool INIR2_CD100::updateData() {
    
    if (sensorStatus == STATUS_NORMAL_MODE || sensorStatus == STATUS_ENGINEERING_MODE) {
        return readDataFrame();
    }
    else if (sensorStatus == STATUS_ON_DEMAND_MODE) {
        return requestData();
    }
}

bool INIR2_CD100::requestData() {
    // read data and actively wait for reply
    // implement once checked if on-demand mode is possible

    /*
    if (!sendCommand(CMD_REQUEST_DATA)) return false;
    return readDataFrame();    
    */
}

bool INIR2_CD100::readUint32(uint32_t& value, uint32_t timeout)
{
    char buffer[9] = {0};

    _serial->setTimeout(timeout);   // TODO: set timeout back to default? or define an universal timeout only once at startup
    size_t n = _serial->readBytes(buffer, 8);

    if (n < 8)
    {
        if (_debug) {
            _debug->print("\n______readBytes buffer smaller than (hex encoded) uint32:\t");
        }
        return false;
    }

    value = strtoul(buffer, nullptr, 16);
    
    if (_debug) {
        _debug->print("\n______readBytes buffer value:\t");
        _debug->print(String(buffer) + "(hex)\t");
        _debug->println(String(value) + "(dec)");
    }

    // ignore cr & lf at the end of each uint32    
    return skipCRLF();
}

bool INIR2_CD100::readDataFrame() {
    
    //log[idxLog++] = "start read dataFrame";
    // as the fcn can be called in the middle of the data transfer
    // first we need to find the starting character
    
    emptyBuffer();  // essential when attempting to read in middle of transfer
    
    if (!waitForStartChar()) return false;
    if (_debug) {
        _debug->println("\n______start char read success");
    }

    SensorData tempSensorData;
    uint32_t temp;

    if (!readSensorDataValues(tempSensorData)) return false;
    //log[idxLog++] = "read SensorData values";
    if (_debug) {
        _debug->println("\n______SensorData values read success");
    }
    
    if (!readUint32(temp) || temp != END_CHAR) return false;
    //log[idxLog++] = "read end char in dataFrame";
    if (_debug) {
        _debug->println("\n______end char read success");
    }
    
    // TODO: perform crc
    
    _data = tempSensorData; // if everything successfull, overwrite data
    return true;
}

bool INIR2_CD100::readSensorDataValues(SensorData& tempSensorData) {
    
    uint32_t temp = 42;

    // TODO: add correct multipliers

    if (!readUint32(temp)) return false;
    tempSensorData.gas_ppm = temp*1;
    if (!readUint32(temp)) return false;
    tempSensorData.faults = temp*1;
    if (!readUint32(temp)) return false;
    tempSensorData.temperature = temp*1;
    
    // engineering and on-demand mode have two extra parameters // TODO: use this fcn for on-demand mode too
    if(sensorStatus == STATUS_ENGINEERING_MODE)
    {
        if (!readUint32(temp)) return false;
        tempSensorData.refAvg = temp*1;
        
        if (!readUint32(temp)) return false;
        tempSensorData.activeAvg = temp*1;
    }
    if (!readUint32(temp)) return false;
    tempSensorData.crc = temp*1;
    if (!readUint32(temp)) return false;
    tempSensorData.crc_inv = temp*1;

    return true;
}

bool INIR2_CD100::readSettings() {
    
    if (!enterConfig()) return false;
    delay(50);
    
    Settings tempSettings;

    _serial->print("[");
    _serial->print(CMD_READ_SETTINGS);
    _serial->print("]");
    //log[idxLog++] = "sent readSettings cmd";

    // first read starting character [
    uint32_t temp;
    if (!readUint32(temp) || temp != START_CHAR) return false;
    //log[idxLog++] = "read start char [";

    if (!readSettingsValues(tempSettings)) return false;
    //log[idxLog++] = "read settings values";
    
    if (!readUint32(temp) || temp != END_CHAR) return false;
    //log[idxLog++] = "read end char ]";
    
    if (!waitAck()) return false;   // final [AK] refers to the readSettings cmd [I]
    //log[idxLog++] = "readSettings final AK";
    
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
    
        // ... TODO: add all other setings
        
        return true;
}

/*
 ********************************
 *            
 ********************************
*/

bool INIR2_CD100::skipCRLF() // only call after successfully reading uint32
{
    char buf[2];
    int bytesRead = _serial->readBytes(buf, 2);    // readBytes contains a timeout if the byte hasn't arrived!
                                                   // otherwise use read() ?
    if (bytesRead != 2) return false;

    return (buf[0] == CR && buf[1] == LF);
}

bool INIR2_CD100::waitForStartChar() {
    
    unsigned long start = millis();
    char buffer[9] = {0};
    uint8_t bufferIdx = 0;


    while (millis() - start < 1.5*SENSOR_PERIOD_MS) {  // TODO: fix hard-coded timeout value?
        while (_serial->available()) {
            
            char c = _serial->read();
            buffer[bufferIdx++] = c;

            if (bufferIdx == 8) // read full hex code (8 bytes) 
            {
                uint32_t startCharBytes = strtoul(buffer, nullptr, 16);
                
                if (startCharBytes == START_CHAR) { 
                    if (_debug) {
                        _debug->print("\n______startCharBytes buffer value:\t");
                        _debug->print(String(buffer) + "(hex)\t");
                        _debug->println(String(startCharBytes) + "(dec)");
                    }
                    return skipCRLF(); 
                }
                else {  // shift to left for new byte to come
                    for (int i = 0; i < bufferIdx-1; i++) {
                        buffer[i] = buffer[i+1];
                    }
                    bufferIdx--;
                }
            }
        }
    }
    if (_debug) {
        _debug->print("waitStartChar timeout");
    }
    return false; // timeout
}

void INIR2_CD100::emptyBuffer() {
    while (_serial->available()) 
        _serial->read();
}

float INIR2_CD100::CO2_percent() {
    const float MAX_PPM = 1000000.0;
    return (_data.gas_ppm / MAX_PPM) * 100.0;
}

INIR2_CD100::SensorData INIR2_CD100::getSensorData() const {
    return _data;
}
INIR2_CD100::Settings INIR2_CD100::getSensorSettings() const {
    return _settings;
}