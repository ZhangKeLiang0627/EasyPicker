#pragma once
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "../hal.h"

class Sensor;

extern SemaphoreHandle_t gFocSyncSem;
extern volatile uint32_t gFocIsrFrames;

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
    void powerAdoptRaw(uint16_t vinRaw, uint16_t tempRaw) override;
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
    void motorSetCurrentPid(float p, float i) override;
    void motorSetCurrentLimit(float amps) override;
    void motorSetVoltageLimit(float volts) override;
    void motorSetFrictionFeedforward(float amps) override;
    float motorFrictionFeedforward() override;
    void motorHoldVoltage(float voltage) override;
    void motorHoldDaxis(float voltage) override;
    void motorWaitValley() override;
    void motorSample() override;
    void motorSamplePower() override;
    void motorSampleProbe(uint16_t count) override;
    void motorScanWindow(uint16_t cycles) override;
    void motorTraceStart(uint16_t samples) override;
    void motorTraceStride(uint16_t stride) override;
    void motorSetVelocityWindow(uint16_t samples) override;
    void motorSetVelocitySource(bool usePll) override;
    void motorSetVelocityIntegralLimit(float amps) override;
    void motorTracePoll() override;
    void motorSetSampleDelay(float us) override;
    void motorDumpPwm() override;
    void motorSetAnglePid(float p) override;
    void motorSetHoldTuning(float bandDeg, float stiffness, float damping) override;
    void motorSetModulation(bool svpwm) override;
    void motorSetAdcClkDiv(uint8_t div) override;
    void motorSetFastPwm(bool enabled) override;
    void motorCalibrateFastPwm() override;
    float motorAngleP() override;
    void motorSetTorque(float amps) override;
    void motorSetAngleTarget(float radians) override;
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
