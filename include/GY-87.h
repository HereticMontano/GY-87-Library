#pragma once
#include "Brujula.h"
#include "Common.h"
#include "Acelerometro.h"
#include "Barometro.h"
#include <esp_timer.h>
#include <cmath>
#include <optional>
#include "driver/gpio.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

class Gy87
{

private:
    static constexpr float GRAVITY_MPS2 = 9.80665f; // 1g = 9.80665 m/s^2;
    static constexpr float RAD_TO_DEG = (180.0f / 3.14159265f);
    static constexpr float DEG_TO_RAD = (3.14159265f / 180.0f);

    gpio_num_t _sclPin;
    gpio_num_t _sdaPin;
    gpio_num_t _intaPin;

    TaskHandle_t _sensorTaskHandle = nullptr;

    std::optional<Brujula> _brujula = std::nullopt;
    std::optional<Acelerometro> _acelerometro = std::nullopt;
    std::optional<Barometro> _barometro = std::nullopt;

    int64_t _lastMicros;
    Vector3F _lastLinearAcceleration;
    Vector3F _lastAcceleration;
    Vector3F _gyro;
    float _linearVelocity = 0.0f;
    float _roll = 0.0f;
    float _pitch = 0.0f;
    float _dt = 0.0f;

    void CalculateAcceleration(Vector3 acceleration)
    {

        _lastAcceleration = {
            .X = (static_cast<float>(acceleration.X) / Acelerometro::ACCELEROMETER_LSB_SENSITIVE) * GRAVITY_MPS2,
            .Y = (static_cast<float>(acceleration.Y) / Acelerometro::ACCELEROMETER_LSB_SENSITIVE) * GRAVITY_MPS2,
            .Z = (static_cast<float>(acceleration.Z) / Acelerometro::ACCELEROMETER_LSB_SENSITIVE) * GRAVITY_MPS2,
        };
    }

    void CalculateGyro(Vector3 gyro)
    {

        _gyro = {
            .X = static_cast<float>(gyro.X) / Acelerometro::GYRO_LSB_ESCALE,
            .Y = static_cast<float>(gyro.Y) / Acelerometro::GYRO_LSB_ESCALE,
            .Z = static_cast<float>(gyro.Z) / Acelerometro::GYRO_LSB_ESCALE};
    }

    void CalculateLinearAcceleration()
    {
        constexpr float SENSIBILITY = 0.2f;

        float rollRad = _roll * DEG_TO_RAD;
        float pitchRad = _pitch * DEG_TO_RAD;

        float gX = -GRAVITY_MPS2 * std::sin(pitchRad);
        float gY = GRAVITY_MPS2 * std::sin(rollRad) * std::cos(pitchRad);
        float gZ = GRAVITY_MPS2 * std::cos(rollRad) * std::cos(pitchRad);

        float linearX = _lastAcceleration.X - gX;
        float linearY = _lastAcceleration.Y - gY;
        float linearZ = _lastAcceleration.Z - gZ;

        if (std::fabs(linearX) > SENSIBILITY)
        {
            _lastLinearAcceleration.X += linearX * _dt;
        }
        else
        {
            _lastLinearAcceleration.X = 0;
        }

        if (std::fabs(linearY) > SENSIBILITY)
        {
            _lastLinearAcceleration.Y += linearY * _dt;
        }
        else
        {
            _lastLinearAcceleration.Y = 0;
        }

        if (std::fabs(linearZ) > SENSIBILITY)
        {
            _lastLinearAcceleration.Z += linearZ * _dt;
        }
        else
        {
            _lastLinearAcceleration.Z = 0;
        }

        _linearVelocity = std::sqrt(_lastLinearAcceleration.X * _lastLinearAcceleration.X +
                                    _lastLinearAcceleration.Y * _lastLinearAcceleration.Y +
                                    _lastLinearAcceleration.Z * _lastLinearAcceleration.Z);
    }

    void CalculateOrientation()
    {
        float ax = _lastAcceleration.X;
        float ay = _lastAcceleration.Y;
        float az = _lastAcceleration.Z;

        float rollAcc = std::atan2(ay, az) * RAD_TO_DEG;
        float pitchAcc = std::atan2(-ax, std::sqrt(ay * ay + az * az)) * RAD_TO_DEG;

        _roll = 0.98f * (_roll + _gyro.X * _dt) + 0.02f * rollAcc;
        _pitch = 0.98f * (_pitch + _gyro.Y * _dt) + 0.02f * pitchAcc;
    }

    static void IRAM_ATTR ChangeSensorIRS(void *arg)
    {
        Gy87 *self = static_cast<Gy87 *>(arg);
        BaseType_t higherPriorityTaskWoken = pdFALSE;

        if (self->_sensorTaskHandle != nullptr)
        {
            vTaskNotifyGiveFromISR(self->_sensorTaskHandle, &higherPriorityTaskWoken);
            if (higherPriorityTaskWoken == pdTRUE)
            {
                portYIELD_FROM_ISR();
            }
        }
    }

    

public:
    Gy87(gpio_num_t sclPin, gpio_num_t sdaPin, gpio_num_t intaPin)
    {
        _sclPin = sclPin;
        _sdaPin = sdaPin;
        _intaPin = intaPin;
        
    }
    void Initialice(TaskHandle_t sensorTaskHandle)
    {
        _brujula.emplace(I2C(_sclPin, _sdaPin));
        _acelerometro.emplace(I2C(_sclPin, _sdaPin));
        _barometro.emplace(I2C(_sclPin, _sdaPin));

        _acelerometro->Initialice();
        _brujula->Initialize();
        _barometro->Initialice();

        _lastMicros = ::esp_timer_get_time();

        gpio_config_t config =
            {
                .pin_bit_mask = 1ULL << _intaPin,
                .mode = GPIO_MODE_INPUT,
                .pull_up_en = GPIO_PULLUP_DISABLE,
                .pull_down_en = GPIO_PULLDOWN_DISABLE,
                .intr_type = GPIO_INTR_POSEDGE

        };
        gpio_config(&config);
        gpio_install_isr_service(0);
       
        _sensorTaskHandle = sensorTaskHandle;
        gpio_isr_handler_add(_intaPin, ChangeSensorIRS, this);
    }

    float GetDt()
    {
        return _dt;
    }

    void UpdateAcceleration()
    {
        Acelerometro::RawSensor sensors = _acelerometro->GetAllRegisters();

        int64_t nowMicro = ::esp_timer_get_time();
        _dt = static_cast<float>(nowMicro - _lastMicros) / 1000000.0f;
        _lastMicros = nowMicro;

        CalculateAcceleration(sensors.RawAcceleration);
        CalculateGyro(sensors.RawGyro);
        CalculateOrientation();
        CalculateLinearAcceleration();
    }

    Vector3F GetAcceleration()
    {
        return _lastAcceleration;
    }

    float GetLinearAcceleration()
    {

        return _linearVelocity;
    }

    Vector3F GetGyro()
    {
        return _gyro;
    }

    float GetRoll()
    {
        return _roll;
    }

    float GetPitch()
    {
        return _pitch;
    }

    float GetTemprature()
    {
        return _barometro->GetTemperature();
    }

    float GetPresure()
    {
        return _barometro->GetAltitud();
    }

    int16_t GetNPoleRadians()
    {
        Vector3 mag = _brujula->GetDirection();

        float ax = _lastAcceleration.X;
        float ay = _lastAcceleration.Y;
        float az = _lastAcceleration.Z;

        float mx = static_cast<float>(mag.X);
        float my = static_cast<float>(mag.Y);
        float mz = static_cast<float>(mag.Z);

        // 1. Calcular los ángulos de inclinación (Roll y Pitch) con el acelerómetro
        float roll = std::atan2(ay, az);
        float pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));

        // 2. Proyectar los 3 ejes de la brújula (X, Y, Z) al plano horizontal de la Tierra
        float cosRoll = std::cos(roll);
        float sinRoll = std::sin(roll);
        float cosPitch = std::cos(pitch);
        float sinPitch = std::sin(pitch);

        float xHorizontal = mx * cosPitch + my * sinRoll * sinPitch + mz * cosRoll * sinPitch;
        float yHorizontal = my * cosRoll - mz * sinRoll;

        // 3. Calcular el rumbo hacia el Norte con las componentes ya niveladas y calcula los grado del radio
        float headingDeg = std::atan2(yHorizontal, xHorizontal) * RAD_TO_DEG;

        // 5. Normalizar al rango de 0° a 360°
        if (headingDeg < 0.0f)
        {
            headingDeg += 360.0f;
        }

        return static_cast<int16_t>(headingDeg);
    }
};