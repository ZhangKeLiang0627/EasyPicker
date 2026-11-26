#include <Arduino.h>
#include <SimpleFOC.h>
#include "../hal_board.h"
#include "../hal_config.h"

namespace
{
    BLDCDriver3PWM pwmDriver(HAL_PIN_MOTOR_PWMA, HAL_PIN_MOTOR_PWMB, HAL_PIN_MOTOR_PWMC);
    BLDCMotor bldcMotor(HAL_MOTOR_POLE_PAIRS);

#if HAL_MOTOR_CURRENT_SENSE
    LowsideCurrentSense phaseCurrentSense(
        HAL_MOTOR_CS_MV_PER_AMP, HAL_PIN_MOTOR_SOA, HAL_PIN_MOTOR_SOB, HAL_PIN_MOTOR_SOC);
#endif

    bool initialized = false;
    MOTOR::Mode activeMode = MOTOR::Mode::velocityOpenLoop;
    bool torqueCurrentEnabled = false;
    uint8_t currentDiagDivider = 0;

    bool rampComplete = false;
    uint32_t rampStartMs = 0;

    uint32_t lastCycleUs = 0;
    uint32_t cycleMaxUs = 0;

#if HAL_MOTOR_STALL_TEST
    uint32_t stallTestStartMs = 0;
    bool stallActive = false;
#endif

    float velocitySum = 0.0f;
    uint16_t velocityCount = 0;
    float velocityMin = 0.0f;
    float velocityMax = 0.0f;
    uint32_t velocityWindowStartMs = 0;

    MotionControlType toSimpleFocMode(MOTOR::Mode mode)
    {
        switch (mode)
        {
            case MOTOR::Mode::velocityOpenLoop:
                return MotionControlType::velocity_openloop;
            case MOTOR::Mode::torqueVoltage:
                return MotionControlType::torque;
            case MOTOR::Mode::velocity:
                return MotionControlType::velocity;
            case MOTOR::Mode::angle:
                return MotionControlType::angle;
            default:
                return MotionControlType::velocity_openloop;
        }
    }

    const char* modeName(MOTOR::Mode mode)
    {
        switch (mode)
        {
            case MOTOR::Mode::velocityOpenLoop:
                return "velocity_openloop";
            case MOTOR::Mode::torqueVoltage:
                return "torque_voltage";
            case MOTOR::Mode::velocity:
                return "velocity";
            case MOTOR::Mode::angle:
                return "angle";
            default:
                return "unknown";
        }
    }

    void setDriverSleep(bool asleep) { digitalWrite(HAL_PIN_MOTOR_NSLEEP, asleep ? LOW : HIGH); }
} // namespace

bool HAL_Board::motorInit()
{
    pinMode(HAL_PIN_MOTOR_NSLEEP, OUTPUT);
    setDriverSleep(true);
    pinMode(HAL_PIN_MOTOR_NFAULT, INPUT_PULLUP);

#if HAL_MOTOR_CLOSED_LOOP
    activeMode = MOTOR::Mode::velocity;
#else
    activeMode = MOTOR::Mode::velocityOpenLoop;
#endif
    motor.mode = activeMode;

#if !HAL_MOTOR_ENABLE
    printf("motor: scaffolding only, HAL_MOTOR_ENABLE=0, driver stays asleep\n");
    printf("motor: planned %d pole pairs, %.1fV supply, %dHz pwm, phases %d/%d/%d\n",
           HAL_MOTOR_POLE_PAIRS,
           HAL_MOTOR_VOLTAGE_SUPPLY,
           HAL_MOTOR_PWM_FREQUENCY,
           HAL_PIN_MOTOR_PWMA,
           HAL_PIN_MOTOR_PWMB,
           HAL_PIN_MOTOR_PWMC);
    return false;
#else
    pwmDriver.voltage_power_supply = HAL_MOTOR_VOLTAGE_SUPPLY;
    pwmDriver.voltage_limit = HAL_MOTOR_VOLTAGE_SUPPLY;
    pwmDriver.pwm_frequency = HAL_MOTOR_PWM_FREQUENCY;
    if (!pwmDriver.init())
    {
        printf("motor: driver init failed\n");
        return false;
    }

    bldcMotor.linkDriver(&pwmDriver);
    bldcMotor.voltage_limit = HAL_MOTOR_VOLTAGE_LIMIT;
    bldcMotor.velocity_limit = HAL_MOTOR_VELOCITY_LIMIT;
    bldcMotor.phase_resistance = HAL_MOTOR_PHASE_RESISTANCE;
    bldcMotor.KV_rating = HAL_MOTOR_KV;
    bldcMotor.current_limit = HAL_MOTOR_CURRENT_RATED;
    bldcMotor.voltage_sensor_align = HAL_MOTOR_ALIGN_VOLTAGE;
    bldcMotor.controller = toSimpleFocMode(activeMode);

    Sensor* sensor = HAL::EncoderSensorPtr();
    if (sensor == nullptr)
    {
        printf("motor: encoder not ready, staying open loop\n");
    }
    else
    {
        bldcMotor.linkSensor(sensor);
        bldcMotor.PID_velocity.P = HAL_MOTOR_VEL_PID_P;
        bldcMotor.PID_velocity.I = HAL_MOTOR_VEL_PID_I;
        bldcMotor.PID_velocity.output_ramp = HAL_MOTOR_VEL_PID_RAMP;
        bldcMotor.PID_velocity.limit = HAL_MOTOR_PID_LIMIT;
        bldcMotor.LPF_velocity.Tf = HAL_MOTOR_VEL_LPF_TF;
        printf("motor: sensor linked, vel PID P=%.3f I=%.2f ramp=%.0f limit=%.2fV lpf=%.3f\n",
               HAL_MOTOR_VEL_PID_P,
               HAL_MOTOR_VEL_PID_I,
               HAL_MOTOR_VEL_PID_RAMP,
               HAL_MOTOR_VOLTAGE_LIMIT,
               HAL_MOTOR_VEL_LPF_TF);
    }

#if HAL_MOTOR_CURRENT_SENSE
    phaseCurrentSense.linkDriver(&pwmDriver);
    if (phaseCurrentSense.init())
    {
        motor.currentSenseReady = true;
        printf("motor: current sense ok, %.1f mV/A, offset %.1f/%.1f/%.1f mV\n",
               HAL_MOTOR_CS_MV_PER_AMP,
               phaseCurrentSense.offset_ia * 1000.0f,
               phaseCurrentSense.offset_ib * 1000.0f,
               phaseCurrentSense.offset_ic * 1000.0f);
    }
    else
    {
        printf("motor: current sense init FAILED\n");
    }
#endif

    bldcMotor.init();

    initialized = true;
    motor.installed = true;
    bldcMotor.target = HAL_MOTOR_CONTROL_TARGET;
    motor.target = HAL_MOTOR_CONTROL_TARGET;

    printf("motor ready: %s, %d pole pairs, Rs %.2f ohm, KV %.0f, Ilim %.2fA, Ulim %.1fV\n",
           modeName(activeMode),
           HAL_MOTOR_POLE_PAIRS,
           HAL_MOTOR_PHASE_RESISTANCE,
           HAL_MOTOR_KV,
           HAL_MOTOR_CURRENT_RATED,
           HAL_MOTOR_VOLTAGE_LIMIT);
    return true;
#endif
}

void HAL_Board::motorEnable()
{
    if (!initialized)
    {
        printf("motor: not initialized, enable ignored\n");
        return;
    }

    setDriverSleep(false);
    delay(HAL_MOTOR_SLEEP_WAKE_DELAY_MS);

    HAL::FocTaskPause();
    bldcMotor.enable();

#if HAL_MOTOR_CLOSED_LOOP
    if (bldcMotor.sensor != nullptr)
    {
        printf("motor: aligning sensor at %.1fV, %d pole pairs\n",
               HAL_MOTOR_ALIGN_VOLTAGE,
               HAL_MOTOR_POLE_PAIRS);

        const float runLimit = bldcMotor.voltage_limit;
        bldcMotor.voltage_limit = HAL_MOTOR_ALIGN_VOLTAGE;
        bldcMotor.voltage_sensor_align = HAL_MOTOR_ALIGN_VOLTAGE;

        const int alignResult = bldcMotor.initFOC();

        bldcMotor.voltage_limit = runLimit;
        motor.focReady = alignResult != 0;

        printf("motor: initFOC -> %d (%s), zero_elec=%.3f rad, dir=%d\n",
               alignResult,
               motor.focReady ? "ok" : "failed",
               bldcMotor.zero_electric_angle,
               static_cast<int>(bldcMotor.sensor_direction));
        if (!motor.focReady)
        {
            printf("motor: alignment failed, staying disabled\n");
            bldcMotor.disable();
            setDriverSleep(true);
            HAL::FocTaskResume();
            return;
        }
        printf("motor: run voltage limit %.2fV\n", runLimit);
    }
#endif

    bldcMotor.target = 0.0f;
    motor.target = 0.0f;
    rampComplete = false;
    rampStartMs = millis();

    lastCycleUs = micros();
#if HAL_MOTOR_STALL_TEST
    stallTestStartMs = millis();
    stallActive = false;
#endif
    cycleMaxUs = 0;

    motor.enabled = true;
    HAL::FocTaskResume();
    printf("motor: enabled, ramping to %.2f rad/s over %.1fs\n",
           HAL_MOTOR_CONTROL_TARGET,
           HAL_MOTOR_RAMP_SECONDS);
}

void HAL_Board::motorDisable()
{
    if (!initialized)
    {
        return;
    }

    bldcMotor.disable();
    motor.enabled = false;
    setDriverSleep(true);
    printf("motor: disabled, driver asleep\n");
}

void HAL_Board::motorUpdate()
{
    if (!initialized || !motor.enabled)
    {
        return;
    }

    const uint32_t nowUs = micros();
    const uint32_t deltaUs = nowUs - lastCycleUs;
    lastCycleUs = nowUs;

    if (deltaUs > cycleMaxUs)
    {
        cycleMaxUs = deltaUs;
    }

    motor.cycleUs = deltaUs;
    motor.cycleMaxUs = cycleMaxUs;

#if HAL_MOTOR_STALL_TEST
    if (stallTestStartMs == 0)
    {
        stallTestStartMs = millis();
    }

    const uint32_t elapsedMs = millis() - stallTestStartMs;
    const uint32_t cycleMs = HAL_MOTOR_STALL_TEST_AT_MS + HAL_MOTOR_STALL_TEST_HOLD_MS;
    const uint32_t phaseMs = elapsedMs % cycleMs;
    const bool shouldStall = phaseMs >= HAL_MOTOR_STALL_TEST_AT_MS;

    if (shouldStall != stallActive)
    {
        stallActive = shouldStall;
        printf("stall test: %s at %lums\n", shouldStall ? "STALL" : "RELEASE", (unsigned long)elapsedMs);
    }

    if (stallActive)
    {
        pwmDriver.setPwm(0.0f, 0.0f, 0.0f);
        return;
    }
#endif

    if (!rampComplete)
    {
        const uint32_t now = millis();
        const float elapsed = static_cast<float>(now - rampStartMs) / 1000.0f;
        const float fraction = elapsed / HAL_MOTOR_RAMP_SECONDS;
        if (fraction >= 1.0f)
        {
            bldcMotor.target = HAL_MOTOR_CONTROL_TARGET;
            rampComplete = true;
        }
        else
        {
            bldcMotor.target = HAL_MOTOR_CONTROL_TARGET * fraction;
        }
    }

    bldcMotor.loopFOC();
    bldcMotor.move();

    motor.voltageQ = bldcMotor.voltage.q;
    motor.voltageD = bldcMotor.voltage.d;
    motor.velocity = bldcMotor.shaftVelocity();
    motor.target = bldcMotor.target;

    const float velocity = HAL::GetEncoderData().measuredRevPerSec * 6.2831853f;
    velocitySum += velocity;
    velocityCount++;
    if (velocityCount == 1 || velocity < velocityMin)
    {
        velocityMin = velocity;
    }
    if (velocityCount == 1 || velocity > velocityMax)
    {
        velocityMax = velocity;
    }

    const uint32_t nowMs = millis();
    if (nowMs - velocityWindowStartMs >= 1000u)
    {
        motor.windowAvg = velocityCount > 0 ? velocitySum / velocityCount : 0.0f;
        motor.windowMin = velocityMin;
        motor.windowMax = velocityMax;
        motor.windowSamples = velocityCount;
        velocitySum = 0.0f;
        velocityCount = 0;
        velocityWindowStartMs = nowMs;
    }

#if HAL_MOTOR_CURRENT_SENSE
    if (motor.currentSenseReady && (++currentDiagDivider >= 4))
    {
        currentDiagDivider = 0;
        const PhaseCurrent_s phases = phaseCurrentSense.getPhaseCurrents();
        motor.currentA = phases.a;
        motor.currentB = phases.b;
        motor.currentC = phases.c;
        motor.currentQ = bldcMotor.current.q;
        motor.currentD = bldcMotor.current.d;
    }
#endif
}

void HAL_Board::motorSetMode(MOTOR::Mode mode)
{
    activeMode = mode;
    motor.mode = mode;

    if (!initialized)
    {
        return;
    }

    bldcMotor.controller = toSimpleFocMode(mode);
    printf("motor: mode -> %s\n", modeName(mode));
}

void HAL_Board::motorSetTarget(float target)
{
    motor.target = target;
    if (initialized)
    {
        bldcMotor.target = target;
        rampComplete = true;
    }
}

void HAL_Board::motorSetVelocityPid(float p, float i)
{
    if (!isnan(p))
    {
        bldcMotor.PID_velocity.P = p;
    }
    if (!isnan(i))
    {
        bldcMotor.PID_velocity.I = i;
    }
    bldcMotor.PID_velocity.limit = HAL_MOTOR_PID_LIMIT;
}

void HAL_Board::motorSetEnabled(bool enabled)
{
    if (enabled)
    {
        motorEnable();
    }
    else
    {
        motorDisable();
    }
}

void HAL_Board::motorResetController()
{
    bldcMotor.PID_velocity.reset();
    bldcMotor.shaft_velocity = 0.0f;
    printf("tune: pid reset\n");
}

void HAL_Board::motorSetVelocityLpf(float lpf)
{
    if (!isnan(lpf) && lpf >= 0.0f)
    {
        bldcMotor.LPF_velocity.Tf = lpf;
    }
}

float HAL_Board::motorVelocityP() { return bldcMotor.PID_velocity.P; }

float HAL_Board::motorVelocityI() { return bldcMotor.PID_velocity.I; }

float HAL_Board::motorVelocityLpf() { return bldcMotor.LPF_velocity.Tf; }

void HAL_Board::motorSetTorqueCurrent(bool enabled)
{
#if HAL_MOTOR_CURRENT_SENSE
    if (enabled && !motor.currentSenseReady)
    {
        printf("current: not ready, ignored\n");
        return;
    }

    HAL::FocTaskPause();

    if (enabled)
    {
        bldcMotor.linkCurrentSense(&phaseCurrentSense);
        bldcMotor.torque_controller = TorqueControlType::foc_current;
        bldcMotor.current_limit = HAL_MOTOR_CURRENT_LIMIT;
        bldcMotor.PID_current_q.P = HAL_MOTOR_IQ_PID_P;
        bldcMotor.PID_current_q.I = HAL_MOTOR_IQ_PID_I;
        bldcMotor.LPF_current_q.Tf = HAL_MOTOR_IQ_LPF_TF;
        bldcMotor.PID_current_d.P = HAL_MOTOR_IQ_PID_P;
        bldcMotor.PID_current_d.I = HAL_MOTOR_IQ_PID_I;
        bldcMotor.LPF_current_d.Tf = HAL_MOTOR_IQ_LPF_TF;
        bldcMotor.PID_velocity.P = HAL_MOTOR_VEL_PID_P_CURRENT;
        bldcMotor.PID_velocity.I = HAL_MOTOR_VEL_PID_I_CURRENT;
        bldcMotor.LPF_velocity.Tf = HAL_MOTOR_VEL_LPF_TF_CURRENT;
        bldcMotor.PID_velocity.limit = HAL_MOTOR_PID_LIMIT_CURRENT;
    }
    else
    {
        bldcMotor.linkCurrentSense(nullptr);
        bldcMotor.torque_controller = TorqueControlType::voltage;
        bldcMotor.PID_velocity.P = HAL_MOTOR_VEL_PID_P;
        bldcMotor.PID_velocity.I = HAL_MOTOR_VEL_PID_I;
        bldcMotor.LPF_velocity.Tf = HAL_MOTOR_VEL_LPF_TF;
        bldcMotor.PID_velocity.limit = HAL_MOTOR_PID_LIMIT;
    }

    bldcMotor.PID_velocity.reset();
    bldcMotor.PID_current_q.reset();
    bldcMotor.PID_current_d.reset();
    torqueCurrentEnabled = enabled;
    motor.torqueCurrent = enabled;

    HAL::FocTaskResume();

    printf("current: foc_current %s, Ilim %.2fA, iq PID P=%.1f I=%.0f\n",
           enabled ? "ON" : "OFF",
           HAL_MOTOR_CURRENT_LIMIT,
           HAL_MOTOR_IQ_PID_P,
           HAL_MOTOR_IQ_PID_I);
#else
    (void)enabled;
    printf("current: HAL_MOTOR_CURRENT_SENSE=0\n");
#endif
}
