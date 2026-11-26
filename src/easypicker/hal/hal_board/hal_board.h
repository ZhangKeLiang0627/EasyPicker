#pragma once
#include "../hal.h"

class Sensor;

class HAL_Board : public HAL
{
public:
    const char* type() override { return "EasyPicker"; }

    void init() override;
    void reboot() override;
    void imuUpdate() override;
    void canInit() override;
    void canUpdate() override;
    bool canSend(const CAN::Frame& frame) override;
    void powerInit() override;
    void powerPoll() override;
    uint16_t powerVinRaw() override;
    uint16_t powerTempRaw() override;
    bool powerCalibrateVin(float realVolts) override;
    bool powerCalibrateTemp(float realCelsius) override;
    void powerResetCalibration() override;
    void rgbInit() override;
    void rgbSetAll(const RGB::Color& color) override;
    void rgbShow() override;
    bool motorInit() override;
    void motorEnable() override;
    void motorDisable() override;
    void motorUpdate() override;
    void motorSetMode(MOTOR::Mode mode) override;
    void motorSetTarget(float target) override;
    void motorSetVelocityPid(float p, float i) override;
    void motorSetVelocityLpf(float lpf) override;
    void motorResetController() override;
    void motorSetTorqueCurrent(bool enabled) override;
    void motorSetEnabled(bool enabled) override;
    float motorVelocityP() override;
    float motorVelocityI() override;
    float motorVelocityLpf() override;
    bool encoderInit() override;
    void encoderUpdate() override;
    Sensor* encoderSensorPtr() override;
    void encoderSetPllBandwidth(float omega) override;
    float encoderPllBandwidth() override;

private:
    void sensorInit();
    void boardIdInit();
};
