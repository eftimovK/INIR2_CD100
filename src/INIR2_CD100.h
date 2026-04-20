#ifndef INIR2_CD100_H
#define INIR2_CD100_H

#include <Arduino.h>
#include "INIR2_CD100_Commands.h"

#define AK 0x5B414B5D
#define NA 0x5B4E415D
#define CR 0x0A
#define LF 0x0D

#define START_CHAR 0x0000005B
#define END_CHAR   0x0000005D

#define STATUS_NORMAL_MODE 1
#define STATUS_ENGINEERING_MODE 2
#define STATUS_ON_DEMAND_MODE 3
#define STATUS_CONFIG_MODE 0

#define SENSOR_PERIOD_MS 1000 // sensor updates data every ~1s

class INIR2_CD100
{
public:
    static constexpr uint32_t multiplier_conc = 1e4f;
    static constexpr uint32_t multiplier_coeff = 1e6f;
    static constexpr uint32_t multiplier_avg = 1e6f;
    static constexpr uint32_t multiplier_zero_span = 1e6f;
    static constexpr uint32_t multiplier_offset = 1e4f;
    static constexpr uint32_t multiplier_temp = 1e1f;

    uint8_t sensorStatus;
    
    // log comments to help in debugging
    String log[51];
    int idxLog = 0;

    struct Settings
    {
        // read and write parameters
        uint32_t sensor_type = 23;
        uint32_t gas_type = 3;
        uint32_t conc_range = 100;
        float high_span_gas_conc = 100.0f;
        float low_span_gas_conc = 2.0f;
        float a_coeff_low_range = 0.2670f;
        float a_coeff_mid_range = 0.0563f;
        float a_coeff_high_range = 0.0563f;
        float n_coeff_low_conc = 0.7250f;
        float n_coeff_mid_conc = 0.4970f;
        float n_coeff_high_conc = 0.4970f;
        float betaneg_coeff_low_range = -0.137f;
        float betaneg_coeff_mid_range = -0.137f;
        float betaneg_coeff_high_range = -0.137f;
        float betapos_coeff_low_range = -0.106f;
        float betapos_coeff_mid_range = -0.106f;
        float betapos_coeff_high_range = -0.106f;
        float alphaneg_coeff = 0.000235f;
        float alphapos_coeff = 0.000363f;
        uint32_t averaging = 12;
        uint32_t baud_rate = 38400;
        uint32_t current_conc_range = 0;
        uint32_t customer_calibration_time = 123032;
        uint32_t customer_calibration_date = 240615;

        // read-only parameters (overwriting will have no effect)
        uint32_t serial_number = 240614001;
        uint32_t time_delay_ms = 25;
        uint32_t firmware_version = 201;
        float Act_1s_Average_Calibrate = 0.001200f;
        float Ref_1s_Average_Calibrate = 0.001200f;
        float zero = 1.0f;
        float span = 4.0f;
        float offset = 0.0f;
        uint32_t calibration_temperature = 2931;

        uint32_t val_crc = 0;
        uint32_t Inv_crc = 0;
    };
    struct SensorData   // TODO: check if all vars are really uint32
    {
        uint32_t gas_ppm = 0;
        uint32_t faults = 0;
        uint32_t temperature = 0;
        uint32_t crc = 0;
        uint32_t crc_inv = 0;

        // extra parameters used in ENGINEERING and ON-DEMAND mode
        uint32_t refAvg = 0;    // Reference 1 sec Average value
        uint32_t activeAvg = 0;
    };

    INIR2_CD100(HardwareSerial& serial, Stream* debugSerial = nullptr);
    bool startup();
    bool setNormalMode();
    bool setEngineeringMode();
    bool setOnDemandMode();
    bool updateData();
    bool requestData();
    bool softReset();
    bool enterConfig();
    SensorData getSensorData() const;
    Settings getSensorSettings() const;
    bool writeSettings(const Settings& userSettings);
    bool readSettings();
    float analogOutputValue(float DACvolts); // TODO: implement analog readout (see pg 22,23)
    float CO2_percent(); 
    
private:
    HardwareSerial* _serial;
    Stream* _debug;

    SensorData _data;
    Settings   _settings;
    
    bool sendCommand(const char cmd);
    bool waitAck(uint32_t timeout = 1500);
    bool waitForStartChar();
    bool readDataFrame();
    bool readUint32(uint32_t& value, uint32_t timeout = 1.5*SENSOR_PERIOD_MS);
    bool readSettingsValues(Settings& tempSettings);
    bool readSensorDataValues(SensorData& tempSensorData);
    uint32_t calcCRC(); // TODO: implement crc
    bool skipCRLF();
    void emptyBuffer();
};

#endif