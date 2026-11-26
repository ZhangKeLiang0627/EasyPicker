#pragma once
#include <cstddef>
#include <cstdint>

class Sensor;

namespace IMU
{
struct Data
{
    float accelX = 0.0f;
    float accelY = 0.0f;
    float accelZ = 0.0f;
    float gyroX = 0.0f;
    float gyroY = 0.0f;
    float gyroZ = 0.0f;
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
    float temperature = 0.0f;
    bool present = false;
};
} // namespace IMU

namespace CAN
{
constexpr uint8_t kMaxDataLength = 8;

struct Frame
{
    uint32_t id = 0;
    uint8_t data[kMaxDataLength] = {0};
    uint8_t length = 0;
    bool extended = false;
    bool remote = false;
};

struct Stats
{
    bool installed = false;
    bool busOff = false;
    const char* state = "stopped";
    uint32_t txCount = 0;
    uint32_t rxCount = 0;
    uint32_t recoverCount = 0;
    uint32_t txErrorCounter = 0;
    uint32_t rxErrorCounter = 0;
};
} // namespace CAN

namespace POWER
{
struct Data
{
    float vinVolts = 0.0f;
    float vinMillivolts = 0.0f;
    float temperatureC = 0.0f;
    float ntcOhm = 0.0f;
    bool valid = false;
};
} // namespace POWER

namespace RGB
{
struct Color
{
    uint8_t r = 0;
    uint8_t g = 0;
    uint8_t b = 0;
};
} // namespace RGB

namespace MOTOR
{
enum class Mode
{
    velocityOpenLoop = 0,
    torqueVoltage,
    torqueCurrent,
    velocity,
    angle,
};

struct Data
{
    bool installed = false;
    bool enabled = false;
    bool focReady = false;
    Mode mode = Mode::velocityOpenLoop;
    float target = 0.0f;
    float velocity = 0.0f;
    float angle = 0.0f;
    float voltageQ = 0.0f;
    float voltageD = 0.0f;
    uint32_t cycleUs = 0;
    uint32_t cycleMaxUs = 0;
    uint32_t sampleUs = 0;
    uint32_t sampleMaxUs = 0;
    uint32_t sampleDeferUs = 0;
    uint32_t focUs = 0;
    uint32_t focRateHz = 0;
    uint32_t outerUs = 0;
    float outerCmd = 0.0f;
    float angleTargetRad = 0.0f;
    float angleActualRad = 0.0f;
    float angleErrRad = 0.0f;
    float outerTarget = 0.0f;
    float outerMeasure = 0.0f;
    uint32_t focMaxUs = 0;
    uint32_t loopUs = 0;
    uint32_t moveUs = 0;
    uint32_t encUs = 0;
    uint32_t tepSpins = 0;
    uint32_t tepSpinsMax = 0;
    uint32_t tepMiss = 0;
    uint32_t glitchCount = 0;
    uint32_t sampleOverrun = 0;
    uint32_t sampleLate = 0;
    uint32_t sampleDiscard = 0;
    float dutyMax = 0.0f;
    float sampleWindowUs = 0.0f;
    float sampleOffsetUs = 0.0f;
    float focHz = 0.0f;
    float windowAvg = 0.0f;
    float windowMin = 0.0f;
    float windowMax = 0.0f;
    uint16_t windowSamples = 0;
    float currentAvg = 0.0f;
    float currentMin = 0.0f;
    float currentMax = 0.0f;
    float voltageAvg = 0.0f;
    float voltageMin = 0.0f;
    float voltageMax = 0.0f;
    float currentA = 0.0f;
    float currentB = 0.0f;
    float currentC = 0.0f;
    float currentQ = 0.0f;
    float currentD = 0.0f;
    uint16_t sampleRawA = 0;
    uint16_t sampleRawB = 0;
    uint16_t sampleRawC = 0;
    uint32_t sampleTimeouts = 0;
    bool currentSenseReady = false;
    bool torqueCurrent = false;
    uint8_t controlMode = 0;
    uint8_t torqueMode = 0;
    float voltageBemf = 0.0f;
    float voltageLimitNow = 0.0f;
};
} // namespace MOTOR

namespace ENCODER
{
struct Data
{
    bool installed = false;
    bool communicationOk = false;
    bool magnetDetected = false;
    uint16_t rawAngle = 0;
    uint16_t rawSpread = 0;
    float angleDeg = 0.0f;
    float velocityRevPerSec = 0.0f;
    float measuredRevPerSec = 0.0f;
    float pllBandwidth = 0.0f;
    uint32_t readCount = 0;
    uint32_t zeroReadCount = 0;
};
} // namespace ENCODER

class HAL
{
private:
    static HAL* instance;

public:
    static HAL* Get();
    static bool Check();
    static bool Inject(HAL* hal);
    static void Destroy();

    HAL() {}
    virtual ~HAL() {}
    virtual const char* type() { return "Base"; }
    virtual void init() {}

    static void Delay(uint32_t milliseconds) { Get()->delay(milliseconds); }
    virtual void delay(uint32_t milliseconds);

    static uint32_t Millis() { return Get()->millis(); }
    virtual uint32_t millis();

    static void Reboot() { Get()->reboot(); }
    virtual void reboot();

    static void ImuUpdate() { Get()->imuUpdate(); }
    virtual void imuUpdate() {}
    static IMU::Data& GetImuData() { return Get()->imu; }

    static void CanInit() { Get()->canInit(); }
    virtual void canInit() {}
    static void CanUpdate() { Get()->canUpdate(); }
    virtual void canUpdate() {}
    static bool CanSend(const CAN::Frame& frame) { return Get()->canSend(frame); }
    virtual bool canSend(const CAN::Frame& frame) { return false; }
    static CAN::Stats& GetCanStats() { return Get()->canStats; }
    static CAN::Frame& GetCanLastRx() { return Get()->canLastRx; }
    static bool CanTakeLastRx(CAN::Frame& frame);

    static void PowerInit() { Get()->powerInit(); }
    virtual void powerInit() {}
    static void PowerPoll() { Get()->powerPoll(); }
    virtual void powerPoll() {}
    static POWER::Data& GetPowerData() { return Get()->power; }

    static void PowerAdoptRaw(uint16_t vinRaw, uint16_t tempRaw) { Get()->powerAdoptRaw(vinRaw, tempRaw); }
    virtual void powerAdoptRaw(uint16_t vinRaw, uint16_t tempRaw) {}
    static uint16_t PowerVinRaw() { return Get()->powerVinRaw(); }
    virtual uint16_t powerVinRaw() { return 0; }
    static uint16_t PowerTempRaw() { return Get()->powerTempRaw(); }
    virtual uint16_t powerTempRaw() { return 0; }
    static bool PowerCalibrateVin(float realVolts) { return Get()->powerCalibrateVin(realVolts); }
    virtual bool powerCalibrateVin(float realVolts) { return false; }
    static bool PowerCalibrateTemp(float realCelsius) { return Get()->powerCalibrateTemp(realCelsius); }
    virtual bool powerCalibrateTemp(float realCelsius) { return false; }
    static void PowerResetCalibration() { Get()->powerResetCalibration(); }
    virtual void powerResetCalibration() {}

    static void RgbInit() { Get()->rgbInit(); }
    virtual void rgbInit() {}
    static void RgbSetAll(const RGB::Color& color) { Get()->rgbSetAll(color); }
    virtual void rgbSetAll(const RGB::Color& color) {}
    static void RgbShow() { Get()->rgbShow(); }
    virtual void rgbShow() {}

    static uint8_t GetBoardId() { return Get()->boardId; }
    static uint8_t GetCanNodeId() { return Get()->canNodeId; }

    static bool MotorInit() { return Get()->motorInit(); }
    virtual bool motorInit() { return false; }
    static void MotorEnable() { Get()->motorEnable(); }
    virtual void motorEnable() {}
    static void MotorDisable() { Get()->motorDisable(); }
    virtual void motorDisable() {}
    static void MotorUpdate() { Get()->motorUpdate(); }
    virtual void motorUpdate() {}
    static void MotorSetMode(MOTOR::Mode mode) { Get()->motorSetMode(mode); }
    virtual void motorSetMode(MOTOR::Mode mode) {}
    static void MotorSetTarget(float target) { Get()->motorSetTarget(target); }
    virtual void motorSetTarget(float target) {}
    static void MotorSetVelocityPid(float p, float i) { Get()->motorSetVelocityPid(p, i); }
    static void MotorSetCurrentPid(float p, float i) { Get()->motorSetCurrentPid(p, i); }
    static void MotorHoldVoltage(float voltage) { Get()->motorHoldVoltage(voltage); }
    virtual void motorSetVelocityPid(float p, float i) {}
    virtual void motorSetCurrentPid(float, float) {}
    virtual void motorHoldVoltage(float) {}
    static void MotorSetCurrentLimit(float amps) { Get()->motorSetCurrentLimit(amps); }
    virtual void motorSetCurrentLimit(float) {}
    static void MotorSetVoltageLimit(float volts) { Get()->motorSetVoltageLimit(volts); }
    virtual void motorSetVoltageLimit(float) {}
    static void MotorSetFrictionFeedforward(float amps) { Get()->motorSetFrictionFeedforward(amps); }
    virtual void motorSetFrictionFeedforward(float) {}
    static float MotorFrictionFeedforward() { return Get()->motorFrictionFeedforward(); }
    virtual float motorFrictionFeedforward() { return 0.0f; }
    static void MotorHoldDaxis(float voltage) { Get()->motorHoldDaxis(voltage); }
    virtual void motorHoldDaxis(float) {}
    static void MotorWaitValley() { Get()->motorWaitValley(); }
    virtual void motorWaitValley() {}
    static void MotorSample() { Get()->motorSample(); }
    virtual void motorSample() {}
    static void MotorSamplePower() { Get()->motorSamplePower(); }
    virtual void motorSamplePower() {}
    static void MotorSampleProbe(uint16_t count) { Get()->motorSampleProbe(count); }
    virtual void motorSampleProbe(uint16_t) {}
    static void MotorScanWindow(uint16_t cycles) { Get()->motorScanWindow(cycles); }
    virtual void motorScanWindow(uint16_t) {}
    static void MotorTraceStart(uint16_t samples) { Get()->motorTraceStart(samples); }
    virtual void motorTraceStart(uint16_t) {}
    static void MotorTraceStride(uint16_t stride) { Get()->motorTraceStride(stride); }
    virtual void motorTraceStride(uint16_t) {}
    static void MotorSetVelocityWindow(uint16_t samples) { Get()->motorSetVelocityWindow(samples); }
    virtual void motorSetVelocityWindow(uint16_t) {}
    static void MotorSetVelocitySource(bool usePll) { Get()->motorSetVelocitySource(usePll); }
    virtual void motorSetVelocitySource(bool) {}
    static void MotorSetVelocityIntegralLimit(float amps) { Get()->motorSetVelocityIntegralLimit(amps); }
    virtual void motorSetVelocityIntegralLimit(float) {}
    static void MotorTracePoll() { Get()->motorTracePoll(); }
    virtual void motorTracePoll() {}
    static void MotorSetSampleDelay(float us) { Get()->motorSetSampleDelay(us); }
    virtual void motorSetSampleDelay(float) {}
    static void MotorDumpPwm() { Get()->motorDumpPwm(); }
    virtual void motorDumpPwm() {}
    static void MotorSetAnglePid(float p) { Get()->motorSetAnglePid(p); }
    static void MotorSetHoldTuning(float bandDeg, float stiffness, float damping) { Get()->motorSetHoldTuning(bandDeg, stiffness, damping); }
    virtual void motorSetHoldTuning(float, float, float) {}
    static void MotorSetAdcClkDiv(uint8_t div) { Get()->motorSetAdcClkDiv(div); }
    virtual void motorSetAdcClkDiv(uint8_t) {}
    static void MotorSetModulation(bool svpwm) { Get()->motorSetModulation(svpwm); }
    virtual void motorSetModulation(bool) {}
    static void MotorSetFastPwm(bool enabled) { Get()->motorSetFastPwm(enabled); }
    virtual void motorSetFastPwm(bool) {}
    static void MotorCalibrateFastPwm() { Get()->motorCalibrateFastPwm(); }
    virtual void motorCalibrateFastPwm() {}
    virtual void motorSetAnglePid(float) {}
    static float MotorAngleP() { return Get()->motorAngleP(); }
    virtual float motorAngleP() { return 0.0f; }
    static void MotorSetTorque(float amps) { Get()->motorSetTorque(amps); }
    virtual void motorSetTorque(float) {}
    static void MotorSetAngleTarget(float radians) { Get()->motorSetAngleTarget(radians); }
    virtual void motorSetAngleTarget(float) {}
    static void MotorSetVelocityLpf(float lpf) { Get()->motorSetVelocityLpf(lpf); }
    virtual void motorSetVelocityLpf(float lpf) {}
    static void MotorResetController() { Get()->motorResetController(); }
    virtual void motorResetController() {}
    static void MotorSetTorqueCurrent(bool enabled) { Get()->motorSetTorqueCurrent(enabled); }
    virtual void motorSetTorqueCurrent(bool enabled) {}
    static void MotorSetEnabled(bool enabled) { Get()->motorSetEnabled(enabled); }
    virtual void motorSetEnabled(bool enabled) {}
    static float MotorVelocityP() { return Get()->motorVelocityP(); }
    virtual float motorVelocityP() { return 0.0f; }
    static float MotorVelocityI() { return Get()->motorVelocityI(); }
    virtual float motorVelocityI() { return 0.0f; }
    static float MotorVelocityLpf() { return Get()->motorVelocityLpf(); }
    virtual float motorVelocityLpf() { return 0.0f; }
    static MOTOR::Data& GetMotorData() { return Get()->motor; }

    static void FocTaskPause() { Get()->focPaused = true; }
    static void FocTaskResume() { Get()->focPaused = false; }
    static bool IsFocPaused() { return Get()->focPaused; }

    static bool EncoderInit() { return Get()->encoderInit(); }
    virtual bool encoderInit() { return false; }
    static void EncoderUpdate() { Get()->encoderUpdate(); }
    virtual void encoderUpdate() {}
    static ENCODER::Data& GetEncoderData() { return Get()->encoder; }
    static Sensor* EncoderSensorPtr() { return Get()->encoderSensorPtr(); }
    virtual Sensor* encoderSensorPtr() { return nullptr; }
    static void EncoderSetPllBandwidth(float omega) { Get()->encoderSetPllBandwidth(omega); }
    virtual void encoderSetPllBandwidth(float) {}
    static float EncoderPllBandwidth() { return Get()->encoderPllBandwidth(); }
    virtual float encoderPllBandwidth() { return 0.0f; }

protected:
    IMU::Data imu;
    CAN::Stats canStats;
    CAN::Frame canLastRx;
    bool canHasPendingRx = false;
    POWER::Data power;
    uint8_t boardId = 0;
    uint8_t canNodeId = 1;
    MOTOR::Data motor;
    ENCODER::Data encoder;
    volatile bool focPaused = false;
};
