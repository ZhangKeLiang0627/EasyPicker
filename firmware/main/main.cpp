#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "soc/mcpwm_reg.h"
#include "esp_adc/adc_oneshot.h"

#include "esp_simplefoc.h"

#include "mt6816_sensor.h"
#include "current_sense/LowsideCurrentSense.h"

namespace
{
    constexpr const char* kTag = "easypicker";

    constexpr gpio_num_t kPinPwmA = GPIO_NUM_17;
    constexpr gpio_num_t kPinPwmB = GPIO_NUM_18;
    constexpr gpio_num_t kPinPwmC = GPIO_NUM_21;
    constexpr gpio_num_t kPinNSleep = GPIO_NUM_47;
    constexpr gpio_num_t kPinNFault = GPIO_NUM_48;

    constexpr gpio_num_t kPinEncCs = GPIO_NUM_38;
    constexpr gpio_num_t kPinEncSck = GPIO_NUM_13;
    constexpr gpio_num_t kPinEncMiso = GPIO_NUM_12;
    constexpr gpio_num_t kPinEncMosi = GPIO_NUM_11;

    constexpr gpio_num_t kPinCurrentA = GPIO_NUM_1;
    constexpr gpio_num_t kPinCurrentB = GPIO_NUM_2;

    constexpr int kPolePairs = 7;
    constexpr float kSupplyVoltage = 12.0f;
    // Caps the Uq command and, because SVPWM centres the phase voltages on
    // voltage_limit/2, also sets the resting duty cycle. Both roles matter: the
    // duty cycle is what leaves room for the low-side current sampling window, so
    // this cannot be pushed toward the 12 V supply without breaking the sampler.
    // 3.0 V leaves the resting duty near 12.5 % and the window ~43 us, which is
    // about the most the two conversions fit into. Measured thresholds:
    //   3.0 V -> duty 12.5 %, window ~43.75 us -> id settles at -0.005 A (healthy)
    //   6.0 V -> duty 25   %, window ~37.50 us -> broken, uq swings 4-4.8 V at rest
    //  12.0 V -> duty 50   %, window ~25.00 us -> id rails -0.77..+0.59 A, heats up
    // Above the threshold the sampler reads outside the all-low-side window, the
    // d-axis integrates the error and the motor draws copper loss with no torque.
    constexpr float kVoltageLimit = 3.0f;
    constexpr float kCurrentSenseMvPerAmp = 271.2f;
    constexpr float kCurrentLimit = 0.3f;
    // Measured phase resistance 5.563 ohm, inductance 1.598 mH. The library's
    // own bandwidth formula (P = L*2pi*BW, I = R*2pi*BW) is unstable here even
    // at 20 Hz, because the low-side sampling delay dominates the phase margin.
    // These values were found by a stability grid instead: 0.2/20 is stable but
    // slow (torque rise 32 ms), 0.5/100 is unstable, 2.0/100 is the sweet spot.
    constexpr float kCurrentPidP = 2.0f;
    constexpr float kCurrentPidI = 100.0f;
    constexpr float kVelocityPidP = 0.25f;
    constexpr float kVelocityPidI = 1.0f;
    constexpr float kVelocityLpf = 0.03f;
    constexpr float kAnglePidP = 8.0f;
    // 30 rad/s lets a 30 deg step overshoot by 1.3 deg; 10 rad/s brings it to
    // 0.2 deg while keeping the step time reasonable.
    constexpr float kAngleVelocityLimit = 10.0f;

    constexpr uint32_t kFocPeriodUs = 100;
#ifndef USE_LEDC_DRIVER
#define USE_LEDC_DRIVER 0
#endif
#ifndef ENABLE_CURRENT_LOOP
#define ENABLE_CURRENT_LOOP 1
#endif
    constexpr float kTargetRevPerSec = 0.0f;

    BLDCDriver3PWM driver(kPinPwmA, kPinPwmB, kPinPwmC, kPinNSleep);
    BLDCMotor motor(kPolePairs);
    MT6816Sensor encoder(kPinEncSck, kPinEncMiso, kPinEncMosi, kPinEncCs);
    LowsideCurrentSense currentSense(kCurrentSenseMvPerAmp, kPinCurrentA, kPinCurrentB);

    volatile float targetValue = kTargetRevPerSec * 6.2831853f;
    volatile bool motorEnabled = false;
    volatile uint32_t focRateHz = 0;
    volatile uint32_t focLoopCount = 0;
    volatile bool loopPaused = false;
    volatile uint32_t sensorCalls = 0;

    float clampF(float value, float low, float high)
    {
        return value < low ? low : (value > high ? high : value);
    }

    const char* motionModeName(MotionControlType mode)
    {
        switch (mode)
        {
            case MotionControlType::torque:
                return "torque";
            case MotionControlType::velocity:
                return "velocity";
            case MotionControlType::angle:
                return "angle";
            case MotionControlType::velocity_openloop:
                return "velocity_openloop";
            case MotionControlType::angle_openloop:
                return "angle_openloop";
            default:
                return "unknown";
        }
    }

    const char* torqueModeName(TorqueControlType mode)
    {
        switch (mode)
        {
            case TorqueControlType::voltage:
                return "voltage";
            case TorqueControlType::dc_current:
                return "dc_current";
            case TorqueControlType::foc_current:
                return "foc_current";
            default:
                return "unknown";
        }
    }

    TaskHandle_t focTaskHandle = nullptr;

    constexpr uint16_t kTraceMax = 1024;
    constexpr uint8_t kTraceDecimator = 10;
    struct TraceSample
    {
        int16_t angleCenti;
        int16_t velocityMilli;
        int16_t voltageMilli;
        int16_t currentMilli;
    };
    TraceSample traceBuf[kTraceMax];
    volatile uint16_t traceCount = 0;
    volatile bool traceActive = false;
    uint8_t traceDecimator = 0;

    void focTask(void*)
    {
        int64_t nextUs = esp_timer_get_time();
        uint32_t count = 0;
        int64_t windowStartUs = nextUs;

        while (true)
        {
            if (!loopPaused)
            {
                motor.loopFOC();
                motor.move(static_cast<float>(targetValue));
                focLoopCount = focLoopCount + 1;

                if (traceActive)
                {
                    if (++traceDecimator >= kTraceDecimator)
                    {
                        traceDecimator = 0;
                        const uint16_t slot = traceCount;
                        if (slot < kTraceMax)
                        {
                            const float angleDeg = motor.shaft_angle * 57.2958f;
                            int32_t angleCenti = static_cast<int32_t>(angleDeg * 100.0f) % 360000;
                            if (angleCenti < 0)
                            {
                                angleCenti += 360000;
                            }
                            traceBuf[slot].angleCenti = static_cast<int16_t>(angleCenti / 10);
                            traceBuf[slot].velocityMilli = static_cast<int16_t>(clampF(motor.shaft_velocity * 1000.0f, -32000.0f, 32000.0f));
                            traceBuf[slot].voltageMilli = static_cast<int16_t>(clampF(motor.voltage.q * 1000.0f, -32000.0f, 32000.0f));
                            traceBuf[slot].currentMilli = static_cast<int16_t>(clampF(motor.current.q * 1000.0f, -32000.0f, 32000.0f));
                            traceCount = slot + 1;
                        }
                        else
                        {
                            traceActive = false;
                        }
                    }
                }
            }

            nextUs += static_cast<int64_t>(kFocPeriodUs);
            const int64_t nowUs = esp_timer_get_time();
            if (nowUs > nextUs + static_cast<int64_t>(kFocPeriodUs) * 4)
            {
                nextUs = nowUs;
            }
            while (esp_timer_get_time() < nextUs)
            {
            }

            if (++count >= 1000u)
            {
                const int64_t elapsed = esp_timer_get_time() - windowStartUs;
                focRateHz = static_cast<uint32_t>(1000000LL * static_cast<int64_t>(count) / (elapsed > 0 ? elapsed : 1));
                count = 0;
                windowStartUs = esp_timer_get_time();
            }
        }
    }

    void applyMode(MotionControlType mode)
    {
        motor.controller = mode;
    }

    void applyTorqueMode(bool useCurrent)
    {
        loopPaused = true;
        vTaskDelay(pdMS_TO_TICKS(20));

        if (useCurrent && currentSense.initialized)
        {
            motor.linkCurrentSense(&currentSense);
            motor.torque_controller = TorqueControlType::foc_current;
        }
        else
        {
            motor.linkCurrentSense(nullptr);
            motor.torque_controller = TorqueControlType::voltage;
        }

        motor.PID_current_q.reset();
        motor.PID_current_d.reset();

        loopPaused = false;
    }

    void handleLine(char* line)
    {
        const char key = line[0];
        const float value = static_cast<float>(atof(line + 1));

        switch (key)
        {
            case 'e':
                motorEnabled = value != 0.0f;
                if (motorEnabled)
                {
                    motor.enable();
                }
                else
                {
                    motor.disable();
                }
                printf("enable=%d\n", motorEnabled ? 1 : 0);
                break;
            case 'v':
                applyMode(MotionControlType::velocity);
                targetValue = value * 6.2831853f;
                printf("target=%.3f rev/s\n", value);
                break;
            case 't':
                applyMode(MotionControlType::velocity);
                targetValue = value;
                printf("target=%.3f rad/s\n", value);
                break;
            case 'x':
            {
                applyMode(MotionControlType::angle);
                const float delta = value * 0.0174532925f;
                targetValue = motor.shaft_angle + delta;
                printf("angle target=%.3f rad (delta %.1f deg)\n", static_cast<float>(targetValue), value);
                break;
            }
            case 'n':
                applyMode(MotionControlType::torque);
                targetValue = value;
                printf("torque=%.3f V\n", value);
                break;
            case 'p':
                motor.PID_velocity.P = value;
                printf("vel P=%.4f\n", value);
                break;
            case 'i':
                motor.PID_velocity.I = value;
                printf("vel I=%.4f\n", value);
                break;
            case 'k':
                motor.P_angle.P = value;
                printf("angle P=%.3f\n", value);
                break;
            case 's':
                printf("state: en=%d ctrl=%d tgt=%.3f | vel=%.3f rad/s (%.3f rev/s) | ang=%.3f rad | foc=%luHz | encErr=%lu magnet=%d\n",
                       motorEnabled ? 1 : 0,
                       static_cast<int>(motor.controller),
                       static_cast<float>(targetValue),
                       motor.shaft_velocity,
                       motor.shaft_velocity / 6.2831853f,
                       motor.shaft_angle,
                       static_cast<unsigned long>(focRateHz),
                       static_cast<unsigned long>(encoder.parityErrors()),
                       encoder.magnetMissing() ? 1 : 0);
                break;
            case 'D':
            {
                // Direct power-stage probe: no sensor feedback, just push a fixed
                // phase vector and watch whether the rotor moves at all.
                const uint16_t before = encoder.lastRaw();
                const float volts = (value > 0.1f) ? value : 3.0f;
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                printf("probe: %.1fV on phase A for 600ms (raw before=%u)\n", volts, before);

                motor.disable();
                vTaskDelay(pdMS_TO_TICKS(50));
                gpio_set_level(kPinNSleep, 1);
                const int levelForced = gpio_get_level(kPinNSleep);
                driver.enable();
                const int levelAfterEnable = gpio_get_level(kPinNSleep);
                printf("probe: nsleep forced=%d afterEnable=%d\n", levelForced, levelAfterEnable);

                for (int step = 0; step < 60; step++)
                {
                    driver.setPwm(volts, 0.0f, 0.0f);
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
                printf("probe: duty=%.3f/%.3f/%.3f\n",
                       driver.dc_a, driver.dc_b, driver.dc_c);
                driver.setPwm(0.0f, 0.0f, 0.0f);
                vTaskDelay(pdMS_TO_TICKS(100));
                printf("probe: raw after=%u (delta signed=%d)\n",
                       static_cast<unsigned>(encoder.lastRaw()),
                       static_cast<int>(static_cast<int16_t>(encoder.lastRaw() - before)));
                loopPaused = false;
                break;
            }
            case 'S':
            {
                // Open-loop rotating field: guarantees motion if the power stage
                // and motor work at all, independent of the sensor.
                const uint16_t before = encoder.lastRaw();
                const float volts = (value > 0.1f) ? value : 2.0f;
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                motor.disable();
                vTaskDelay(pdMS_TO_TICKS(30));
                motor.enable();
                printf("sweep: %.1fV rotating field (raw before=%u)\n", volts, before);

                float angleEl = 0.0f;
                uint16_t mid = before;
                int32_t travel = 0;
                uint16_t prevRaw = before;
                for (int step = 0; step < 400; step++)
                {
                    motor.setPhaseVoltage(volts, 0.0f, angleEl);
                    angleEl += 0.08f;
                    if (angleEl > 6.2831853f)
                    {
                        angleEl -= 6.2831853f;
                    }
                    vTaskDelay(pdMS_TO_TICKS(8));

                    // The FOC loop is paused, so the sensor is ours to read here.
                    encoder.getSensorAngle();
                    const uint16_t nowRaw = encoder.lastRaw();
                    int32_t delta = static_cast<int16_t>(nowRaw - prevRaw);
                    travel += delta;
                    prevRaw = nowRaw;
                    if (step == 200)
                    {
                        mid = nowRaw;
                    }
                }
                motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
                vTaskDelay(pdMS_TO_TICKS(50));
                printf("sweep: mid=%u end=%u net travel=%ld counts (before=%u)\n",
                       static_cast<unsigned>(mid),
                       static_cast<unsigned>(prevRaw),
                       static_cast<long>(travel),
                       static_cast<unsigned>(before));
                loopPaused = false;
                break;
            }
            case 'R':
            {
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                for (int i = 0; i < 6; i++)
                {
                    uint16_t high = 0;
                    uint16_t low = 0;
                    encoder.readWords(high, low);
                    printf("spi: high=0x%04X low=0x%04X -> raw=%u\n",
                           high, low, static_cast<unsigned>(static_cast<uint16_t>(((high << 8) | low) >> 2)));
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
                loopPaused = false;
                break;
            }
            case 'W':
            {
                const float v = (value > 0.0f) ? value : 2.0f;
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                motor.enable();
                motor.setPhaseVoltage(v, 0.0f, 0.0f);
                vTaskDelay(pdMS_TO_TICKS(20));
                const uint32_t st0 = REG_READ(MCPWM_TIMER0_STATUS_REG(0));
                const uint32_t st1 = REG_READ(MCPWM_TIMER0_STATUS_REG(0));
                const uint32_t cmpA = REG_READ(MCPWM_GEN0_TSTMP_A_REG(0)) & 0xFFFF;
                const uint32_t cmpB = REG_READ(MCPWM_GEN1_TSTMP_A_REG(0)) & 0xFFFF;
                const uint32_t cmpC = REG_READ(MCPWM_GEN2_TSTMP_A_REG(0)) & 0xFFFF;
                printf("pwm: timer0=%lu then %lu | compare A=%lu B=%lu C=%lu | duty=%.3f/%.3f/%.3f\n",
                       static_cast<unsigned long>(st0 & 0xFFFF),
                       static_cast<unsigned long>(st1 & 0xFFFF),
                       static_cast<unsigned long>(cmpA),
                       static_cast<unsigned long>(cmpB),
                       static_cast<unsigned long>(cmpC),
                       driver.dc_a, driver.dc_b, driver.dc_c);
                loopPaused = false;
                break;
            }
            case 'P':
            {
                const int pin = (value > 0.0f) ? static_cast<int>(value) : 47;
                gpio_config_t cfg = {};
                cfg.pin_bit_mask = 1ULL << pin;
                cfg.mode = GPIO_MODE_INPUT_OUTPUT;
                cfg.pull_up_en = GPIO_PULLUP_DISABLE;
                cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
                cfg.intr_type = GPIO_INTR_DISABLE;
                const esp_err_t cfgErr = gpio_config(&cfg);
                gpio_set_level(static_cast<gpio_num_t>(pin), 1);
                esp_rom_delay_us(100);
                const int hi = gpio_get_level(static_cast<gpio_num_t>(pin));
                gpio_set_level(static_cast<gpio_num_t>(pin), 0);
                esp_rom_delay_us(100);
                const int lo = gpio_get_level(static_cast<gpio_num_t>(pin));
                printf("gpio %d: cfgErr=%d set1->read %d, set0->read %d\n", pin, cfgErr, hi, lo);
                break;
            }
            case 'L':
            {
                motor.enable();
                gpio_config_t cfg = {};
                cfg.pin_bit_mask = (1ULL << kPinNSleep) | (1ULL << kPinNFault);
                cfg.mode = GPIO_MODE_INPUT_OUTPUT;
                cfg.pull_up_en = GPIO_PULLUP_ENABLE;
                cfg.pull_up_en = GPIO_PULLUP_DISABLE;
                cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
                cfg.intr_type = GPIO_INTR_DISABLE;
                gpio_config(&cfg);
                esp_rom_delay_us(50);
                printf("drv: initialized=%d enabled=%d ulim=%.2f supply=%.2f nsleep=%d nfault=%d\n",
                       driver.initialized,
                       static_cast<int>(motor.enabled),
                       driver.voltage_limit,
                       driver.voltage_power_supply,
                       static_cast<int>(gpio_get_level(kPinNSleep)),
                       static_cast<int>(gpio_get_level(kPinNFault)));
                break;
            }
            case 'I':
            {
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                motor.disable();
                vTaskDelay(pdMS_TO_TICKS(50));
                const int result = motor.initFOC();
                printf("initFOC -> %d zero_elec=%.4f dir=%d\n",
                       result,
                       motor.zero_electric_angle,
                       static_cast<int>(motor.sensor_direction));
                loopPaused = false;
                break;
            }
            case 'r':
                printf("enc: raw=%u reads=%lu err=%lu magnet=%d | loops=%lu foc=%luHz\n",
                       static_cast<unsigned>(encoder.lastRaw()),
                       static_cast<unsigned long>(encoder.readCalls()),
                       static_cast<unsigned long>(encoder.parityErrors()),
                       encoder.magnetMissing() ? 1 : 0,
                       static_cast<unsigned long>(focLoopCount),
                       static_cast<unsigned long>(focRateHz));
                break;
            case 'F':
            {
                const int result = motor.initFOC();
                printf("initFOC -> %d zero_elec=%.4f dir=%d\n",
                       result,
                       motor.zero_electric_angle,
                       static_cast<int>(motor.sensor_direction));
                break;
            }
            case 'g':
                printf("loops=%lu sensor=%lu foc=%luHz\n",
                       static_cast<unsigned long>(focLoopCount),
                       static_cast<unsigned long>(sensorCalls),
                       static_cast<unsigned long>(focRateHz));
                break;
            case 'q':
                motor.PID_current_q.P = value;
                printf("iq P=%.3f\n", value);
                break;
            case 'u':
                motor.PID_current_q.I = value;
                printf("iq I=%.1f\n", value);
                break;
            case 'o':
                motor.LPF_current_q.Tf = value;
                printf("iq lpf=%.5f\n", value);
                break;
            case 'a':
                motor.P_angle.limit = value;
                printf("angle vel limit=%.2f rad/s\n", value);
                break;
            case 'l':
                {
                    // Caps the Uq command. Assigning the member alone does nothing:
                    // the library caches the limit inside PID_current_q/d at init(),
                    // and only updateVoltageLimit() pushes a new value down to them.
                    //
                    // Ceiling is driver.voltage_limit, not the supply. Raising this
                    // past the driver limit narrows the low-side sampling window
                    // until the sampler reads garbage and the d-axis rails; the
                    // driver's own limit is what keeps that in check.
                    const float ceiling = driver.voltage_limit;
                    const float cap = (value > 0.0f && value <= ceiling) ? value : motor.voltage_limit;
                    motor.updateVoltageLimit(cap);
                    printf("ulim=%.2fV (sampling-safe ceiling %.2fV) -> iq PID limit %.2fV\n",
                           motor.voltage_limit, ceiling, motor.PID_current_q.limit);
                    break;
                }
            case 'j':
                {
                    // Same story: PID_velocity.limit is what actually bounds the torque
                    // request under foc_current, and only updateCurrentLimit() refreshes it.
                    const float cap = (value >= 0.0f && value <= 5.0f) ? value : motor.current_limit;
                    motor.updateCurrentLimit(cap);
                    printf("ilim=%.2fA -> velocity PID limit %.2fA\n",
                           motor.current_limit, motor.PID_velocity.limit);
                    break;
                }
            case 'z':
                motor.LPF_velocity.Tf = value;
                printf("vel lpf=%.4f\n", value);
                break;
            case 'w':
                motor.PID_velocity.output_ramp = value;
                printf("vel ramp=%.0f\n", value);
                break;
            case 'c':
                applyTorqueMode(value != 0.0f);
                printf("torque mode -> %s\n", torqueModeName(motor.torque_controller));
                break;
            case 'M':
                printf("mode: motion=%s torque=%s | currentSense=%d linkDriver=%d\n",
                       motionModeName(motor.controller),
                       torqueModeName(motor.torque_controller),
                       currentSense.initialized ? 1 : 0,
                       currentSense.driver != nullptr ? 1 : 0);
                printf("mode: ulim=%.2fV ilim=%.2fA vlim=%.2f | velP=%.4f velI=%.4f velD=%.4f lpf=%.4f ramp=%.0f | angP=%.3f angLim=%.2f\n",
                       motor.voltage_limit,
                       motor.current_limit,
                       motor.velocity_limit,
                       motor.PID_velocity.P,
                       motor.PID_velocity.I,
                       motor.PID_velocity.D,
                       motor.LPF_velocity.Tf,
                       motor.PID_velocity.output_ramp,
                       motor.P_angle.P,
                       motor.P_angle.limit);
                printf("mode: iqPID P=%.2f I=%.0f | iq=%.3fA id=%.3fA | uq=%.3fV ud=%.3fV\n",
                       motor.PID_current_q.P,
                       motor.PID_current_q.I,
                       motor.current.q,
                       motor.current.d,
                       motor.voltage.q,
                       motor.voltage.d);
                break;
            case 'T':
                traceCount = 0;
                traceDecimator = 0;
                traceActive = true;
                printf("trace: started, %u samples at %luHz (%.0fms)\n",
                       static_cast<unsigned>(kTraceMax),
                       static_cast<unsigned long>(10000u / kTraceDecimator),
                       1000.0f * static_cast<float>(kTraceMax) * kTraceDecimator / 10000.0f);
                break;
            case 'A':
            {
                traceActive = false;
                const uint16_t n = traceCount;
                printf("trace begin n=%u\n", static_cast<unsigned>(n));
                for (uint16_t i = 0; i < n; i++)
                {
                    printf("%d %d %d %d\n",
                           traceBuf[i].angleCenti,
                           traceBuf[i].velocityMilli,
                           traceBuf[i].voltageMilli,
                           traceBuf[i].currentMilli);
                }
                printf("trace end\n");
                break;
            }
            case 'K':
            {
                // Measure R and L, then hand the numbers to the library's
                // bandwidth-based current controller design.
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(10));
                motor.enable();
                const int result = motor.characteriseMotor(kVoltageLimit);
                printf("charact: result %d | R=%.3f ohm L=%.6f H | loopFOC %luus (%.0fHz)\n",
                       result,
                       motor.phase_resistance,
                       motor.phase_inductance,
                       static_cast<unsigned long>(motor.loopfoc_time_us),
                       motor.loopfoc_time_us > 0 ? 1e6f / motor.loopfoc_time_us : 0.0f);
                loopPaused = false;
                break;
            }
            case 'B':
            {
                const float bw = (value > 0.0f) ? value : 300.0f;
                const int result = motor.tuneCurrentController(bw);
                printf("tune: bw=%.0fHz result %d -> iqP %.4f iqI %.1f | loopFOC %luus\n",
                       bw, result, motor.PID_current_q.P, motor.PID_current_q.I,
                       static_cast<unsigned long>(motor.loopfoc_time_us));
                break;
            }
            case 'Y':
            {
                // Velocity step response. Pauses the main loop and drives the step
                // here so every sample is taken by the real control path.
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(10));
                motor.enable();
                motor.controller = MotionControlType::velocity;

                targetValue = 0.0f;
                for (int i = 0; i < 400; i++)
                {
                    motor.loopFOC();
                    motor.move(0.0f);
                    esp_rom_delay_us(60);
                }

                const float stepRad = (value > 0.0f ? value : 1.0f) * 6.2831853f;
                const uint16_t maxN = kTraceMax;
                uint16_t n = 0;
                int32_t startUs = esp_timer_get_time();
                for (uint16_t i = 0; i < maxN; i++)
                {
                    motor.loopFOC();
                    motor.move(stepRad);
                    traceBuf[i].velocityMilli = static_cast<int16_t>(clampF(motor.shaft_velocity * 1000.0f, -32000.0f, 32000.0f));
                    traceBuf[i].currentMilli = static_cast<int16_t>(clampF(motor.current.q * 1000.0f, -32000.0f, 32000.0f));
                    n++;
                    esp_rom_delay_us(60);
                }
                const int32_t elapsedUs = esp_timer_get_time() - startUs;
                loopPaused = false;

                const float dtMs = static_cast<float>(elapsedUs) / 1000.0f / static_cast<float>(n);
                float peak = -1e9f;
                float t10 = -1.0f;
                float t90 = -1.0f;
                float tSettle = -1.0f;
                for (uint16_t i = 0; i < n; i++)
                {
                    const float v = traceBuf[i].velocityMilli / 1000.0f;
                    if (v > peak) peak = v;
                    if (t10 < 0.0f && v >= 0.1f * stepRad) t10 = i * dtMs;
                    if (t90 < 0.0f && v >= 0.9f * stepRad) t90 = i * dtMs;
                }
                for (uint16_t i = n; i > 0; i--)
                {
                    const float v = traceBuf[i - 1].velocityMilli / 1000.0f;
                    if (fabsf(v - stepRad) > 0.05f * stepRad)
                    {
                        tSettle = i * dtMs;
                        break;
                    }
                }
                float sumTail = 0.0f;
                float sumSqTail = 0.0f;
                const uint16_t tailStart = static_cast<uint16_t>(n * 6 / 10);
                const uint16_t tailCount = n - tailStart;
                for (uint16_t i = tailStart; i < n; i++)
                {
                    const float v = traceBuf[i].velocityMilli / 1000.0f;
                    sumTail += v;
                    sumSqTail += v * v;
                }
                const float meanTail = tailCount > 0 ? sumTail / tailCount : 0.0f;
                const float varTail = tailCount > 0 ? (sumSqTail / tailCount) - (meanTail * meanTail) : 0.0f;
                const float sdTail = varTail > 0.0f ? sqrtf(varTail) : 0.0f;

                printf("vstep: %.2frad/s dt%.2fms | t10 %.0fms t90 %.0fms | peak %+.1f%% | ss mean %.2f sd %.2f (%.0f%%)\n",
                       stepRad, dtMs, t10, t90,
                       (peak / stepRad - 1.0f) * 100.0f,
                       meanTail, sdTail,
                       meanTail != 0.0f ? fabsf(sdTail / meanTail) * 100.0f : 0.0f);
                (void)tSettle;

                printf("vstep: ilim=%.2f ulim=%.2f pidlim=%.2f | first samples (ms:vel:iq)\n",
                       motor.current_limit, motor.voltage_limit, motor.PID_velocity.limit);
                for (uint16_t i = 0; i < 40 && i < n; i++)
                {
                    printf("  %5.1f %6.2f %+6.3f\n",
                           i * dtMs,
                           traceBuf[i].velocityMilli / 1000.0f,
                           traceBuf[i].currentMilli / 1000.0f);
                }
                break;
            }
            case 'Z':
            {
                // Cost breakdown. The low-side path waits for a fresh MCPWM full
                // event, so it dominates when the loop cannot keep up.
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(10));
                motor.enable();

                const uint32_t timerCfg1 = REG_READ(MCPWM_TIMER0_CFG1_REG(0));
                const uint32_t prescale = timerCfg1 & 0xFFu;
                const uint32_t periodTicks = (timerCfg1 >> 8) & 0xFFFFu;
                const float pwmHz = 80000000.0f / (2.0f * static_cast<float>(prescale + 1) * static_cast<float>(periodTicks + 1));

                // Separate ADC cost from the sync wait: time raw oneshot reads.
                {
                    adc_oneshot_unit_handle_t unit = nullptr;
                    adc_oneshot_unit_init_cfg_t unitCfg = {};
                    unitCfg.unit_id = ADC_UNIT_1;
                    if (adc_oneshot_new_unit(&unitCfg, &unit) == ESP_OK)
                    {
                        adc_oneshot_chan_cfg_t chanCfg = {};
                        chanCfg.atten = ADC_ATTEN_DB_12;
                        chanCfg.bitwidth = ADC_BITWIDTH_DEFAULT;
                        if (adc_oneshot_config_channel(unit, ADC_CHANNEL_0, &chanCfg) == ESP_OK &&
                            adc_oneshot_config_channel(unit, ADC_CHANNEL_1, &chanCfg) == ESP_OK)
                        {
                            int v = 0;
                            const uint32_t a0 = esp_timer_get_time();
                            for (int i = 0; i < 500; i++)
                            {
                                adc_oneshot_read(unit, ADC_CHANNEL_0, &v);
                                adc_oneshot_read(unit, ADC_CHANNEL_1, &v);
                            }
                            const float twoChUs = static_cast<float>(esp_timer_get_time() - a0) / 500.0f;
                            printf("adc: two-channel oneshot read %.1fus (no PWM sync)\n", twoChUs);
                        }
                        adc_oneshot_del_unit(unit);
                    }
                }

                // Measure the real carrier by counting direction flips.
                const uint32_t statusReg = MCPWM_TIMER0_STATUS_REG(0);
                uint32_t flips = 0;
                uint32_t prevDir = (REG_READ(statusReg) & MCPWM_TIMER0_DIRECTION) ? 1u : 0u;
                const int64_t flipStart = esp_timer_get_time();
                while (esp_timer_get_time() - flipStart < 2000)
                {
                    const uint32_t dir = (REG_READ(statusReg) & MCPWM_TIMER0_DIRECTION) ? 1u : 0u;
                    if (dir != prevDir)
                    {
                        flips++;
                        prevDir = dir;
                    }
                }
                const float spanUs = static_cast<float>(esp_timer_get_time() - flipStart);
                const float toggleHz = flips * 1000000.0f / spanUs;

                PhaseCurrent_s sink;
                uint32_t csMinUs = 0xFFFFFFFFu;
                uint32_t csMaxUs = 0;
                uint32_t csSumUs = 0;
                for (int i = 0; i < 500; i++)
                {
                    const uint32_t s0 = esp_timer_get_time();
                    sink = currentSense.getPhaseCurrents();
                    const uint32_t dt = esp_timer_get_time() - s0;
                    csSumUs += dt;
                    if (dt < csMinUs) csMinUs = dt;
                    if (dt > csMaxUs) csMaxUs = dt;
                }
                const float csUs = static_cast<float>(csSumUs) / 500.0f;
                uint32_t t0 = 0;
                uint32_t t1 = 0;

                t0 = esp_timer_get_time();
                for (int i = 0; i < 500; i++)
                {
                    encoder.getSensorAngle();
                }
                t1 = esp_timer_get_time();
                const float encUs = static_cast<float>(t1 - t0) / 500.0f;

                t0 = esp_timer_get_time();
                for (int i = 0; i < 500; i++)
                {
                    motor.loopFOC();
                }
                t1 = esp_timer_get_time();
                const float focUs = static_cast<float>(t1 - t0) / 500.0f;

                t0 = esp_timer_get_time();
                for (int i = 0; i < 500; i++)
                {
                    motor.move(static_cast<float>(targetValue));
                }
                t1 = esp_timer_get_time();
                const float moveUs = static_cast<float>(t1 - t0) / 500.0f;

                loopPaused = false;
                printf("pwm: req %.0fHz | reg decode %.0fHz | flips %.0f toggles/s -> carrier %.0fHz\n",
                       static_cast<float>(driver.pwm_frequency),
                       pwmHz,
                       toggleHz,
                       toggleHz * 0.5f);
                printf("cost: sensor %.1fus | currentSense avg %.1fus min %lu max %lu | loopFOC %.1fus | move %.1fus\n",
                       encUs, csUs,
                       static_cast<unsigned long>(csMinUs),
                       static_cast<unsigned long>(csMaxUs),
                       focUs, moveUs);
                printf("cost: loopFOC minus( sensor + currentSense ) = %.1fus | budget %luus\n",
                       focUs - encUs - csUs, static_cast<unsigned long>(kFocPeriodUs));
                printf("cost: ia=%.3f ib=%.3f ic=%.3f | measured loop %luHz\n",
                       sink.a, sink.b, sink.c,
                       static_cast<unsigned long>(focRateHz));
                break;
            }
            case 'V':
            {
                // Standstill jitter metric. Runs the full loop (current + outer)
                // while sampling, so it sees exactly what the user feels.
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                float minAng = 1e9f;
                float maxAng = -1e9f;
                float minIq = 1e9f;
                float maxIq = -1e9f;
                float minUq = 1e9f;
                float maxUq = -1e9f;
                for (int i = 0; i < 600; i++)
                {
                    motor.loopFOC();
                    motor.move(static_cast<float>(targetValue));
                    if (i > 150)
                    {
                        const float ang = motor.shaft_angle;
                        if (ang < minAng) minAng = ang;
                        if (ang > maxAng) maxAng = ang;
                        if (motor.current.q < minIq) minIq = motor.current.q;
                        if (motor.current.q > maxIq) maxIq = motor.current.q;
                        if (motor.voltage.q < minUq) minUq = motor.voltage.q;
                        if (motor.voltage.q > maxUq) maxUq = motor.voltage.q;
                    }
                }
                loopPaused = false;
                printf("standstill: angle pp=%.3f deg | iq %+.0f..%+.0f mA | uq %+.3f..%+.3f V\n",
                       (maxAng - minAng) * 57.2958f,
                       minIq * 1000.0f, maxIq * 1000.0f,
                       minUq, maxUq);
                break;
            }
            case 'C':
            {
                printf("curSense: init=%d driver=%d pins A=%d B=%d\n",
                       currentSense.initialized ? 1 : 0,
                       currentSense.driver != nullptr ? 1 : 0,
                       static_cast<int>(kPinCurrentA),
                       static_cast<int>(kPinCurrentB));
                break;
            }
            case 'U':
            {
                // Per-task CPU share plus each core's idle share. This is the honest
                // answer to "is the FOC task saturating the CPU": the loop spin-waits
                // on both the tick deadline and the carrier event, so measuring
                // wall-clock occupancy of the work itself would understate it.
                char stats[1400];
                vTaskGetRunTimeStats(stats);
                printf("task            run(us)   cpu%%\n%s\n", stats);
                break;
            }
            case 'h':
                printf("e v t x n p i k s | M=mode T=trace A=dump C=cursense r F g L W P S D U h\n");
                break;
            default:
                break;
        }
    }

    void consoleTask(void*)
    {
        char line[64];
        size_t length = 0;

        while (true)
        {
            uint8_t byte = 0;
            const int received = uart_read_bytes(UART_NUM_0, &byte, 1, pdMS_TO_TICKS(20));
            if (received == 1)
            {
                if (byte == '\r' || byte == '\n')
                {
                    if (length > 0)
                    {
                        line[length] = '\0';
                        handleLine(line);
                        length = 0;
                    }
                }
                else if (length < sizeof(line) - 2)
                {
                    line[length++] = static_cast<char>(byte);
                }
            }
        }
    }
}

extern "C" void app_main(void)
{
    Serial.begin(115200, UART_NUM_0, 43, 44);
    vTaskDelay(pdMS_TO_TICKS(200));

    ESP_LOGI(kTag, "ESP-IDF SimpleFOC port starting");

    if (encoder.begin() != ESP_OK)
    {
        ESP_LOGE(kTag, "encoder init failed");
        return;
    }
    motor.linkSensor(&encoder);

    driver.voltage_power_supply = kSupplyVoltage;
    // Deliberately tied to the Uq cap rather than the supply: SVPWM derives its
    // centring offset from this value, so it also governs the resting duty cycle
    // and therefore the width of the low-side sampling window. See kVoltageLimit.
    driver.voltage_limit = kVoltageLimit;
    driver.pwm_frequency = 25000;
#if USE_LEDC_DRIVER
    const int driverResult = driver.init({0, 1, 2});
#else
    const int driverResult = driver.init(0);
#endif
    if (driverResult != 1)
    {
        ESP_LOGE(kTag, "driver init failed");
        return;
    }
    ESP_LOGI(kTag, "driver mode: %s", USE_LEDC_DRIVER ? "LEDC" : "MCPWM");
    motor.linkDriver(&driver);

    motor.foc_modulation = SpaceVectorPWM;
    motor.controller = MotionControlType::velocity;
    motor.torque_controller = TorqueControlType::voltage;

#if ENABLE_CURRENT_LOOP
    currentSense.linkDriver(&driver);
    if (currentSense.init())
    {
        motor.linkCurrentSense(&currentSense);
        motor.torque_controller = TorqueControlType::foc_current;
        ESP_LOGI(kTag, "current sense ready, low-side iq control enabled");
    }
    else
    {
        ESP_LOGW(kTag, "current sense init failed, falling back to voltage mode");
    }
#else
    ESP_LOGW(kTag, "current loop disabled at build time, voltage mode");
#endif

    motor.voltage_limit = kVoltageLimit;
    motor.current_limit = kCurrentLimit;
    // Library defaults (P=3, I=300) are far too aggressive for this motor: with
    // the low-side sampling delay they form a limit cycle that shakes the shaft
    // while standing still (3.4 deg peak-to-peak). Measured peak-to-peak angle
    // at standstill: 3.0 -> 1.54 deg, 0.5 -> 1.14, 0.2 -> 0.044, 0.1 -> 0.022.
    motor.PID_current_q.P = kCurrentPidP;
    motor.PID_current_q.I = kCurrentPidI;
    motor.PID_current_d.P = kCurrentPidP;
    motor.PID_current_d.I = kCurrentPidI;
    motor.velocity_limit = 30.0f;
    motor.PID_velocity.P = kVelocityPidP;
    motor.PID_velocity.I = kVelocityPidI;
    motor.PID_velocity.D = 0.0f;
    motor.PID_velocity.output_ramp = 1000.0f;
    motor.LPF_velocity.Tf = kVelocityLpf;
    motor.P_angle.P = kAnglePidP;

    motor.init();
    // init() calls updateVelocityLimit(), which copies velocity_limit into
    // P_angle.limit, so the angle limit has to be applied afterwards.
    motor.P_angle.limit = kAngleVelocityLimit;
    const int alignResult = motor.initFOC();
    ESP_LOGI(kTag, "initFOC -> %d, zero_elec=%.4f rad, dir=%d",
             alignResult,
             motor.zero_electric_angle,
             static_cast<int>(motor.sensor_direction));

    targetValue = 0.0f;

    xTaskCreatePinnedToCore(focTask, "foc", 8192, nullptr, 20, &focTaskHandle, 1);
    xTaskCreatePinnedToCore(consoleTask, "console", 4096, nullptr, 5, nullptr, 0);

    ESP_LOGI(kTag, "ready, type h for commands");
}
