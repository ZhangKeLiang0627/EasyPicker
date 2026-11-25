#include <Arduino.h>
#include <SimpleFOC.h>
#include "../hal_board.h"
#include "../hal_config.h"

namespace
{
    BLDCDriver3PWM pwmDriver(HAL_PIN_MOTOR_PWMA, HAL_PIN_MOTOR_PWMB, HAL_PIN_MOTOR_PWMC);
    BLDCMotor bldcMotor(HAL_MOTOR_POLE_PAIRS);

#if HAL_MOTOR_CURRENT_SENSE
    InlineCurrentSense phaseCurrentSense(
        HAL_MOTOR_CS_MV_PER_AMP, HAL_PIN_MOTOR_SOA, HAL_PIN_MOTOR_SOB, HAL_PIN_MOTOR_SOC);
#endif

    bool initialized = false;
    MOTOR::Mode activeMode = MOTOR::Mode::velocityOpenLoop;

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

    activeMode = MOTOR::Mode::velocityOpenLoop;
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
    pwmDriver.voltage_limit = HAL_MOTOR_VOLTAGE_LIMIT;
    pwmDriver.pwm_frequency = HAL_MOTOR_PWM_FREQUENCY;
    if (!pwmDriver.init())
    {
        printf("motor: driver init failed\n");
        return false;
    }

    bldcMotor.linkDriver(&pwmDriver);
    bldcMotor.voltage_limit = HAL_MOTOR_VOLTAGE_LIMIT;
    bldcMotor.velocity_limit = HAL_MOTOR_VELOCITY_LIMIT;
    bldcMotor.controller = toSimpleFocMode(activeMode);

#if HAL_MOTOR_CURRENT_SENSE
    phaseCurrentSense.linkDriver(&pwmDriver);
    if (phaseCurrentSense.init())
    {
        bldcMotor.linkCurrentSense(&phaseCurrentSense);
        bldcMotor.current_limit = HAL_MOTOR_CURRENT_LIMIT;
        motor.currentSenseReady = true;
        printf("motor: current sense ready, %.1f mV/A, %.0f ohm termination\n",
               HAL_MOTOR_CS_MV_PER_AMP,
               HAL_MOTOR_CS_TERM_OHM);
    }
    else
    {
        printf("motor: current sense init failed, torque mode will be unavailable\n");
    }
#endif

    bldcMotor.init();

    initialized = true;
    motor.installed = true;
    printf("motor ready: %s, %d pole pairs\n", modeName(activeMode), HAL_MOTOR_POLE_PAIRS);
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
    bldcMotor.enable();
    motor.enabled = true;
    printf("motor: enabled\n");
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

    bldcMotor.loopFOC();
    bldcMotor.move();

    motor.voltageQ = bldcMotor.voltage.q;
    motor.voltageD = bldcMotor.voltage.d;
    motor.velocity = bldcMotor.shaftVelocity();
    motor.target = bldcMotor.target;

#if HAL_MOTOR_CURRENT_SENSE
    if (motor.currentSenseReady)
    {
        motor.currentA = bldcMotor.currents.a;
        motor.currentB = bldcMotor.currents.b;
        motor.currentC = bldcMotor.currents.c;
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
    }
}
