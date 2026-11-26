#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <ImuDrv.hpp>
#include "../hal_board.h"
#include "../hal_config.h"

namespace
{
    SensorQMI8658 imuDevice;
    uint32_t lastImuTick = 0;
    constexpr float kYawDeadbandDps = 0.6f;

    uint8_t scanBus()
    {
        uint8_t found = 0;
        Serial.printf("i2c scan (sda=%d scl=%d):", HAL_PIN_I2C_SDA, HAL_PIN_I2C_SCL);
        for (uint8_t address = 1; address < 127; address++)
        {
            Wire.beginTransmission(address);
            if (Wire.endTransmission() == 0)
            {
                Serial.printf(" 0x%02X", address);
                found++;
            }
        }
        Serial.printf(" -> %u device(s)\n", found);
        return found;
    }
} // namespace

void HAL_Board::sensorInit()
{
    Wire.begin(HAL_PIN_I2C_SDA, HAL_PIN_I2C_SCL, 100000);

    if (scanBus() == 0)
    {
        Serial.printf("i2c: no device acked, bus idle high but nothing responds (check imu soldering)\n");
    }

    const uint8_t addresses[] = {QMI8658_L_SLAVE_ADDRESS, QMI8658_H_SLAVE_ADDRESS};
    for (uint8_t address : addresses)
    {
        if (imuDevice.begin(Wire, address))
        {
            imu.present = true;
            break;
        }
    }

    if (!imu.present)
    {
        Serial.printf("qmi8658 not found at 0x%02X / 0x%02X\n", QMI8658_L_SLAVE_ADDRESS, QMI8658_H_SLAVE_ADDRESS);
        return;
    }

    imuDevice.configAccel(AccelFullScaleRange::FS_8G, 1000.0f, SensorQMI8658::LpfMode::MODE_0);
    imuDevice.configGyro(GyroFullScaleRange::FS_1000_DPS, 1000.0f, SensorQMI8658::LpfMode::MODE_0);
    imuDevice.enableAccel();
    imuDevice.enableGyro();

    Serial.printf("qmi8658 ready, chip id 0x%02X\n", imuDevice.getChipID());
}

void HAL_Board::imuUpdate()
{
    if (!imu.present)
    {
        return;
    }

    uint32_t now = millis();
    float dt = (now - lastImuTick) / 1000.0f;
    lastImuTick = now;
    if (dt <= 0.0f || dt > 0.2f)
    {
        dt = 0.05f;
    }

    if (imuDevice.isDataReady(static_cast<uint8_t>(ImuBase::DataReadyMask::ACCEL)))
    {
        AccelerometerData accel;
        if (imuDevice.readAccel(accel))
        {
            imu.accelX = accel.mps2.x;
            imu.accelY = accel.mps2.y;
            imu.accelZ = accel.mps2.z;
        }
    }

    if (imuDevice.isDataReady(static_cast<uint8_t>(ImuBase::DataReadyMask::GYRO)))
    {
        GyroscopeData gyro;
        if (imuDevice.readGyro(gyro))
        {
            imu.gyroX = gyro.dps.x;
            imu.gyroY = gyro.dps.y;
            imu.gyroZ = gyro.dps.z;
        }
    }

    imu.temperature = imuDevice.getTemperature();
    imu.roll = atan2f(imu.accelY, imu.accelZ) * 180.0f / (float)M_PI;
    imu.pitch = atan2f(-imu.accelX, sqrtf(imu.accelY * imu.accelY + imu.accelZ * imu.accelZ)) * 180.0f / (float)M_PI;

    if (fabsf(imu.gyroZ) > kYawDeadbandDps)
    {
        imu.yaw += imu.gyroZ * dt;
    }
}
