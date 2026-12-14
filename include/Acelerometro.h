#pragma once
#include "Common.h"
#include "I2C.h"
#include <array>
#include <esp_rom_sys.h>

class Acelerometro
{
public:
    struct RawSensor
    {
        Vector3 RawAcceleration;
        Vector3 RawGyro;
    };
    static constexpr uint16_t ACCELEROMETER_LSB_SENSITIVE = 4096; // (8g AFS_SEL 2) = 4096
    static constexpr float GYRO_LSB_ESCALE = 32.8f;               // Escala ±1000 °/s

private:

    static constexpr uint8_t ADD_MPU6050 = 0x68;

    static constexpr uint8_t REG_SMPLRT_DIV = 0x19;
    static constexpr uint8_t REG_CONFIG = 0x1A;
    static constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
    static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
    static constexpr uint8_t REG_INT_PIN_CFG = 0x37;
    static constexpr uint8_t REG_INT_ENABLE = 0x38;
    static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
    static constexpr uint8_t REG_GYRO_XOUT_H = 0x43;
    static constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
    

    static constexpr uint8_t MPU_WAKE_UP = 0x00;
    static constexpr uint8_t MPU_I2C_BYPASS_EN = 0x02;
    static constexpr uint8_t MODE_CONFIG = 0x03;  // Medition 44hz
    static constexpr uint8_t GYRO_CONFIG = 0x10;  // ±1000 °/s (FS_SEL = 2)
    static constexpr uint8_t ACCEL_CONFIG = 0x10; // 8g AFS_SEL = 2
    static constexpr uint8_t DATA_RDY_EN = 0x01;
    static constexpr uint8_t SMPLRT_DIV = 0x03;

    Vector3 _offSetAcceleration;
    Vector3 _offSetGyro;

    I2C _communicationI2C;

    void SetOffSet()
    {
        int32_t sumAccelerationX = 0;
        int32_t sumAccelerationY = 0;
        int32_t sumAccelerationZ = 0;

        int32_t sumGyroX = 0;
        int32_t sumGyroY = 0;
        int32_t sumGyroZ = 0;

        constexpr uint8_t takes = 200;

        for (uint8_t i = 0; i < takes; i++)
        {
            RawSensor raw = GetAllRawRegisters();

            sumAccelerationX += raw.RawAcceleration.X;
            sumAccelerationY += raw.RawAcceleration.Y;
            sumAccelerationZ += raw.RawAcceleration.Z;

            sumGyroX += raw.RawGyro.X;
            sumGyroY += raw.RawGyro.Y;
            sumGyroZ += raw.RawGyro.Z;

            esp_rom_delay_us(4000);
        }

        _offSetAcceleration.X = static_cast<int16_t>(sumAccelerationX / takes);
        _offSetAcceleration.Y = static_cast<int16_t>(sumAccelerationY / takes);
        _offSetAcceleration.Z = static_cast<int16_t>(sumAccelerationZ / takes) - ACCELEROMETER_LSB_SENSITIVE;

        _offSetGyro.X = static_cast<int16_t>(sumGyroX / takes);
        _offSetGyro.Y = static_cast<int16_t>(sumGyroY / takes);
        _offSetGyro.Z = static_cast<int16_t>(sumGyroZ / takes);
    }

    RawSensor GetAllRawRegisters()
    {
        std::array<uint8_t, 14> dataAcceAndGyro = _communicationI2C.I2cReadRegs<14>(REG_ACCEL_XOUT_H);

        return RawSensor{
            .RawAcceleration{.X = static_cast<int16_t>(dataAcceAndGyro[0] << 8 | dataAcceAndGyro[1]),
                             .Y = static_cast<int16_t>(dataAcceAndGyro[2] << 8 | dataAcceAndGyro[3]),
                             .Z = static_cast<int16_t>(dataAcceAndGyro[4] << 8 | dataAcceAndGyro[5])},
            .RawGyro{.X = static_cast<int16_t>(dataAcceAndGyro[8] << 8 | dataAcceAndGyro[9]),
                     .Y = static_cast<int16_t>(dataAcceAndGyro[10] << 8 | dataAcceAndGyro[11]),
                     .Z = static_cast<int16_t>(dataAcceAndGyro[12] << 8 | dataAcceAndGyro[13])}};
    }

public:
    Acelerometro(I2C i2c) : _communicationI2C(i2c)
    {
        _communicationI2C.SetAddresDevice(ADD_MPU6050);
    }

    void Initialice()
    {        
        _communicationI2C.Init();

        _communicationI2C.I2cWriteReg(REG_PWR_MGMT_1, MPU_WAKE_UP);
        _communicationI2C.I2cWriteReg(REG_INT_PIN_CFG, MPU_I2C_BYPASS_EN);
        esp_rom_delay_us(10000);

        _communicationI2C.I2cWriteReg(REG_CONFIG, MODE_CONFIG);
        _communicationI2C.I2cWriteReg(REG_GYRO_CONFIG, GYRO_CONFIG);
        _communicationI2C.I2cWriteReg(REG_ACCEL_CONFIG, ACCEL_CONFIG);

        _communicationI2C.I2cWriteReg(REG_SMPLRT_DIV, SMPLRT_DIV);
        _communicationI2C.I2cWriteReg(REG_INT_ENABLE, DATA_RDY_EN);        
        esp_rom_delay_us(10000);
        SetOffSet();
    };

    RawSensor GetAllRegisters()
    {
        RawSensor sensors = GetAllRawRegisters();
        sensors.RawAcceleration.X -= _offSetAcceleration.X;
        sensors.RawAcceleration.Y -= _offSetAcceleration.Y;
        sensors.RawAcceleration.Z -= _offSetAcceleration.Z;

        sensors.RawGyro.X -= _offSetGyro.X;
        sensors.RawGyro.Y -= _offSetGyro.Y;
        sensors.RawGyro.Z -= _offSetGyro.Z;

        return sensors;
    }

    Vector3 GetRawAcceleration()
    {
        std::array<uint8_t, 6> dataAcceleration = _communicationI2C.I2cReadRegs<6>(REG_ACCEL_XOUT_H);

        return {
            .X = static_cast<int16_t>(dataAcceleration[0] << 8 | dataAcceleration[1]),
            .Y = static_cast<int16_t>(dataAcceleration[2] << 8 | dataAcceleration[3]),
            .Z = static_cast<int16_t>(dataAcceleration[4] << 8 | dataAcceleration[5])};
    };

    Vector3 GetAccelerationOffSet()
    {
        Vector3 vectorAcceleration = GetRawAcceleration();
        vectorAcceleration.X -= _offSetAcceleration.X;
        vectorAcceleration.Y -= _offSetAcceleration.Y;
        vectorAcceleration.Z -= _offSetAcceleration.Z;

        return vectorAcceleration;
    };

    Vector3 GetRawGyro()
    {
        std::array<uint8_t, 6> dataGyro = _communicationI2C.I2cReadRegs<6>(REG_GYRO_XOUT_H);

        return {
            .X = static_cast<int16_t>(dataGyro[0] << 8 | dataGyro[1]),
            .Y = static_cast<int16_t>(dataGyro[2] << 8 | dataGyro[3]),
            .Z = static_cast<int16_t>(dataGyro[4] << 8 | dataGyro[5])};
    };

    Vector3 GetGyroOffSet()
    {
        Vector3 gyro = GetRawGyro();
        gyro.X -= _offSetGyro.X;
        gyro.Y -= _offSetGyro.Y;
        gyro.Z -= _offSetGyro.Z;

        return gyro;
    };
};