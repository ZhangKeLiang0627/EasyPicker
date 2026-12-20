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
#include "nvs.h"
#include "nvs_flash.h"

#include "picker_encoder.h"
#include "current_sense/LowsideCurrentSense.h"

#include "picker_gripper.h"
#include "picker_proto.h"
#include "picker_led.h"
#include "picker_imu.h"
#include "picker_can.h"
#include "picker_power.h"
#include "picker_ble.h"
#include "picker_link.h"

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

    constexpr gpio_num_t kPinLedData = GPIO_NUM_14;
    constexpr uint16_t kLedCount = 24;
    constexpr int kPinI2cSda = 4;
    constexpr int kPinI2cScl = 5;
    constexpr gpio_num_t kPinDip1 = GPIO_NUM_40;
    constexpr gpio_num_t kPinDip2 = GPIO_NUM_41;
    constexpr gpio_num_t kPinDip4 = GPIO_NUM_42;
    constexpr gpio_num_t kPinCanTx = GPIO_NUM_6;
    constexpr gpio_num_t kPinCanRx = GPIO_NUM_7;
    constexpr int kPinNtcAdc = 10;
    constexpr int kPinVbusAdc = 8;

    constexpr int kPolePairs = 7;
    constexpr float kSupplyVoltage = 24.0f;
    // The q-axis voltage ceiling: how large a command the current loop may hand to
    // the modulator. Derived, never chosen - SVPWM's midpoint clamp keeps the phase
    // voltages inside 0..Vdc only while the command stays under Vdc/sqrt(3). Past
    // that the waveform flattens, the motor stops receiving the voltage the loop
    // thinks it applied, and the d-axis integrator winds up on the mismatch until
    // it rails: copper loss, no torque, a hot motor.
    //
    // Tied to the supply rather than to driver.voltage_limit. An earlier revision
    // gave both the same constant, which let the loop command 3.0 V while the
    // bridge could deliver only 1.73 V - permanently on the edge of clipping.
    constexpr float kUqLimit = kSupplyVoltage / 1.7320508f;
    // Rail used while the current sense measures its zero offsets.
    //
    // LowsideCurrentSense::calibrateOffsets() drives all three phases with
    // setPwm(voltage_limit/2), so the duty it produces is voltage_limit/(2*Vdc).
    // The routine does not synchronise with the carrier - it takes 2000 samples
    // wherever they land - so at the full rail (50 % duty) about half fall on the
    // high side and the offsets come out wrong. 3.0 V puts that duty at 6.25 % on
    // this board's 24 V rail, leaving a 94 % low-side window to calibrate in.
    constexpr float kCalibrationRail = 3.0f;
    constexpr float kCurrentSenseMvPerAmp = 271.2f;
    constexpr float kCurrentLimit = 1.0f;
    constexpr float kDebugStepCurrentCapA = 0.40f;
    constexpr float kDebugStepVelocityCapRadS = 3.0f;
    constexpr float kDebugStepMaxDeg = 90.0f;
    // 2808 spec sheet: 4.5 ohm phase resistance, 3.4 mH line inductance.
    //
    // The current loop is deliberately slower than the library's bandwidth
    // formula suggests. Holding still at a 24 V rail leaves each phase carrying
    // tens of millivolts, so the shunt mostly reports the conversion's own
    // noise; a 2.0/100 loop amplified that into a few hundred milliamps of
    // ripple, and the position loop turned the ripple into a visible twitch.
    // Halving both terms drops the ripple below what the encoder can resolve
    // without giving up response a gripper needs.
    //
    // Measured on the X position-step recorder on the BARE motor shaft (the
    // gripper linkage was not fitted yet), 10 deg step, 0.4 A cap, 10 rad/s
    // limit: t50 50-65 ms, t90 120-250 ms, overshoot 2-7 %, residual hold
    // 0.1-1.4 deg peak-to-peak depending on shaft angle (the loose wire
    // harness adds a position-dependent torque on the bare shaft). Refit and
    // re-check with X once the gripper is assembled.
    //
    // Position gain 15: the old 5 made the step behave like a 200 ms RC
    // (read as "springy" to the hand). Much above 20 oscillates at ~2 Hz on
    // the bare shaft because the velocity loop below cannot match it.
    //
    // Velocity gain 0.12 with a 4 ms feedback filter: the window estimator
    // (mt6816_sensor) already averages 6 ms, and the extra 1st-order lag plus
    // the 47 Hz current loop uses up the phase margin quickly. p=0.4 with the
    // older 50 ms filter limit-cycled at ~8 Hz (+-1.5 deg).
    //
    // Current loop: keep P=1 / I=50 (the derivation is above). Raising the
    // integral toward the R/L-derived value is not possible on this low-side
    // sampler - the current feedback has isolated 1-2 A glitches, and a
    // faster integral turns each glitch into a torque kick. The current
    // feedback filter is widened from the library default (1/(2*pi*300) =
    // 0.53 ms) to 1.5 ms with the same goal, damping the glitch without
    // giving up the 47 Hz loop.
    constexpr float kCurrentPidP = 1.0f;
    constexpr float kCurrentPidI = 50.0f;
    constexpr float kCurrentLpf = 0.0015f;
    constexpr float kVelocityPidP = 0.12f;
    constexpr float kVelocityPidI = 1.0f;
    constexpr float kVelocityLpf = 0.004f;
    constexpr float kAnglePidP = 15.0f;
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
    picker::encoder::Mt6816Sensor encoder(kPinEncSck, kPinEncMiso, kPinEncMosi, kPinEncCs);
    LowsideCurrentSense currentSense(kCurrentSenseMvPerAmp, kPinCurrentA, kPinCurrentB);

    volatile float targetValue = kTargetRevPerSec * 6.2831853f;
    volatile bool motorEnabled = false;
    volatile uint32_t focRateHz = 0;
    volatile uint32_t focLoopCount = 0;
    volatile bool loopPaused = false;
    volatile uint32_t sensorCalls = 0;

    // SVPWM waveform dump for a serial plotter.
    //
    // Computed, never applied: the phase duties are derived from a virtual
    // electrical angle and printed, while the bridge keeps doing whatever it was
    // already doing. Nothing here touches motor.move() or the PWM registers, so
    // the dump is safe to run with the motor energised or idle.
    // Waveform capture.
    //
    // Sampled by electrical angle, not by wall clock. A fixed 10 ms grid was tried
    // first and produced unusable traces: at 3 rev/s the electrical period is 48 ms,
    // so only four or five points landed per cycle and the shape was pure aliasing.
    // Worse, a free-running timebase has no fixed phase relationship to the rotor,
    // so successive cycles slid past each other exactly like an untriggered scope.
    //
    // Here the FOC loop - already running at ~4 kHz - stores a frame every time the
    // electrical angle advances by kWaveAngleStepRad, so a capture always spans
    // exactly one revolution and always starts from the same angle. The console
    // task then drains the buffer at whatever pace the UART can take, which
    // decouples the sample rate from 115200 baud.
    volatile bool waveActive = false;
    constexpr float kWaveAngleStepRad = 6.2831853f / 72.0f;
    constexpr int kWaveFrames = 72;
    float waveAngleAccum = 0.0f;
    float waveLastAngle = 0.0f;
    volatile bool waveReady = false;
    float waveBufA[kWaveFrames];
    float waveBufB[kWaveFrames];
    float waveBufC[kWaveFrames];
    int waveFill = 0;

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

    // Position-step response recorder (the X command).
    //
    // The legacy T/A trace is 1 s and encodes the absolute angle, which is too
    // short and too coarse to judge a PID step response. This buffer records
    // relative to the angle at the step so full resolution fits in int16:
    // 0.01 deg, 1 mrad/s, 1 mA, plus a per-sample timestamp in ms.
    constexpr uint16_t kStepMax = 2048;
    struct StepSample
    {
        int16_t timeMs;
        int16_t angleCentiDeg;
        int16_t velocityMilli;
        int16_t currentMilli;
        int16_t targetCentiDeg;
    };
    StepSample stepBuf[kStepMax];
    volatile uint16_t stepCount = 0;
    volatile bool stepActive = false;
    uint8_t stepDecimator = 0;
    uint8_t stepDecim = 2;
    float stepStartDeg = 0.0f;
    float stepTargetDeg = 0.0f;
    int64_t stepStartUs = 0;

    void captureStepSample()
    {
        if (stepCount >= kStepMax)
        {
            stepActive = false;
            return;
        }
        if (++stepDecimator < stepDecim)
        {
            return;
        }
        stepDecimator = 0;
        const uint16_t slot = stepCount;
        const int64_t nowUs = esp_timer_get_time();
        const float relDeg = motor.shaft_angle * 57.29578f - stepStartDeg;
        const float tgtDeg = stepTargetDeg - stepStartDeg;
        StepSample& sample = stepBuf[slot];
        sample.timeMs = static_cast<int16_t>((nowUs - stepStartUs) / 1000);
        sample.angleCentiDeg = static_cast<int16_t>(clampF(relDeg * 100.0f, -32000.0f, 32000.0f));
        sample.velocityMilli = static_cast<int16_t>(clampF(motor.shaft_velocity * 1000.0f, -32000.0f, 32000.0f));
        sample.currentMilli = static_cast<int16_t>(clampF(motor.current.q * 1000.0f, -32000.0f, 32000.0f));
        sample.targetCentiDeg = static_cast<int16_t>(clampF(tgtDeg * 100.0f, -32000.0f, 32000.0f));
        stepCount = static_cast<uint16_t>(slot + 1);
        if (stepCount >= kStepMax)
        {
            stepActive = false;
        }
    }

    void captureWaveFrame()
    {
        // Called from the FOC loop, so it must never block. Only stores.
        const float angle = motor.electrical_angle;
        float delta = angle - waveLastAngle;
        if (delta < 0.0f)
        {
            delta += 6.2831853f;   // wrap
        }
        waveLastAngle = angle;
        waveAngleAccum += delta;

        if (waveAngleAccum < kWaveAngleStepRad)
        {
            return;
        }
        waveAngleAccum -= kWaveAngleStepRad;
        if (waveAngleAccum < 0.0f)
        {
            waveAngleAccum = 0.0f;
        }

        if (waveFill < kWaveFrames && !waveReady)
        {
            waveBufA[waveFill] = 100.0f * driver.dc_a;
            waveBufB[waveFill] = 100.0f * driver.dc_b;
            waveBufC[waveFill] = 100.0f * driver.dc_c;
            if (++waveFill >= kWaveFrames)
            {
                waveReady = true;
            }
        }
    }

    void focTask(void*)
    {
        int64_t nextUs = esp_timer_get_time();
        uint32_t count = 0;
        int64_t windowStartUs = nextUs;

        while (true)
        {
            if (!loopPaused)
            {
                // The configured cap is the hard ceiling. The gripper state machine,
                // the debug commands and #PARAM all write motor.current_limit, so the
                // loop re-checks it every cycle: a stale high value survives at most
                // one period instead of until the next applyLimits().
                const float capA = picker::gripper::config().maxCurrentA;
                if (motor.current_limit > capA)
                {
                    motor.updateCurrentLimit(capA);
                }

                motor.loopFOC();
                motor.move(static_cast<float>(targetValue));
                focLoopCount = focLoopCount + 1;

                if (waveActive)
                {
                    captureWaveFrame();
                }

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

                if (stepActive)
                {
                    captureStepSample();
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
                    // Re-enabling must never jump: the stale target may be a whole
                    // travel away, and a wound-up velocity integrator turns that into
                    // a full-torque lunge on the first cycle.
                    if (motor.controller == MotionControlType::angle)
                    {
                        targetValue = motor.shaft_angle;
                    }
                    motor.PID_velocity.reset();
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
                picker::gripper::suspend();
                applyMode(MotionControlType::angle);
                const float limitA = fminf(picker::gripper::config().maxCurrentA, kDebugStepCurrentCapA);
                motor.updateCurrentLimit(limitA);
                motor.updateVelocityLimit(kDebugStepVelocityCapRadS);
                motorEnabled = true;
                motor.enable();
                const float stepDeg = clampF(value, -kDebugStepMaxDeg, kDebugStepMaxDeg);
                const float delta = stepDeg * 0.0174532925f;
                targetValue = motor.shaft_angle + delta;
                printf("angle target=%.3f rad (delta %.1f deg%s, limit %.2fA, gripper suspended)\n",
                       static_cast<float>(targetValue),
                       stepDeg,
                       stepDeg != value ? " clamped" : "",
                       limitA);
                break;
            }
            case 'X':
            {
                // One-shot position step with a full-length recording: sets the
                // target, records the loop for up to 2048 samples and dumps the
                // whole trace, so a PID change can be judged from the numbers
                // instead of from the feel of the mechanism.
                //   X<deltaDeg> [capA] [velRadS] [decim]
                float deltaDeg = value;
                float capA = kDebugStepCurrentCapA;
                float velRate = kDebugStepVelocityCapRadS;
                float decimF = 2.0f;
                sscanf(line, "X%f %f %f %f", &deltaDeg, &capA, &velRate, &decimF);
                deltaDeg = clampF(deltaDeg, -kDebugStepMaxDeg, kDebugStepMaxDeg);
                const float cfgCap = picker::gripper::config().maxCurrentA;
                capA = clampF(fminf(capA, cfgCap), 0.05f, cfgCap);
                velRate = clampF(velRate, 0.2f, 8.0f);
                int decim = static_cast<int>(decimF + 0.5f);
                decim = (decim < 1) ? 1 : ((decim > 8) ? 8 : decim);

                if (!picker::gripper::isFocReady() || !picker::gripper::isCalibrated())
                {
                    printf("xstep: refused, zero or travel not calibrated\n");
                    break;
                }
                if (picker::gripper::isBusy())
                {
                    printf("xstep: refused, busy\n");
                    break;
                }
                const float bus = picker::power::busVolts();
                if (!(bus >= 17.0f))
                {
                    printf("xstep: refused, bus=%.1fV < 17V\n", static_cast<double>(bus));
                    break;
                }

                picker::gripper::suspend();
                applyMode(MotionControlType::angle);
                motor.updateCurrentLimit(capA);
                motor.updateVelocityLimit(velRate);
                motor.PID_velocity.reset();
                motor.PID_current_q.reset();
                motor.PID_current_d.reset();
                motorEnabled = true;
                motor.enable();
                targetValue = motor.shaft_angle;
                vTaskDelay(pdMS_TO_TICKS(350));

                stepStartDeg = motor.shaft_angle * 57.29578f;
                stepTargetDeg = stepStartDeg + deltaDeg;
                stepStartUs = esp_timer_get_time();
                stepDecim = static_cast<uint8_t>(decim);
                stepDecimator = 0;
                stepCount = 0;
                stepActive = true;
                targetValue = stepTargetDeg * 0.0174532925f;

                const int64_t deadlineUs = stepStartUs + 6000000LL;
                while (stepActive && esp_timer_get_time() < deadlineUs && !picker::link::abortRequested())
                {
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
                const bool stepAborted = stepActive && picker::link::abortRequested();
                stepActive = false;

                // Park the bridge again; the next !START re-owns the gripper.
                motorEnabled = false;
                motor.disable();
                motor.updateCurrentLimit(cfgCap);
                motor.updateVelocityLimit(30.0f);

                const uint16_t n = stepCount;
                const float totalMs = n > 1 ? static_cast<float>(stepBuf[n - 1].timeMs) : 0.0f;
                float ssDeg = 0.0f;
                const uint16_t tailStart = (n > 40u) ? static_cast<uint16_t>(n - (n / 10u)) : n;
                for (uint16_t i = tailStart; i < n; ++i)
                {
                    ssDeg += stepBuf[i].angleCentiDeg / 100.0f;
                }
                if (n > tailStart)
                {
                    ssDeg /= static_cast<float>(n - tailStart);
                }
                const float mag = fabsf(deltaDeg);
                const float sgn = (deltaDeg >= 0.0f) ? 1.0f : -1.0f;
                float peak = 0.0f;
                float t10 = -1.0f;
                float t50 = -1.0f;
                float t90 = -1.0f;
                for (uint16_t i = 0; i < n; ++i)
                {
                    const float a = sgn * stepBuf[i].angleCentiDeg / 100.0f;
                    const float t = static_cast<float>(stepBuf[i].timeMs);
                    if (a > peak)
                    {
                        peak = a;
                    }
                    if (mag > 0.0f)
                    {
                        if (t10 < 0.0f && a >= 0.10f * mag) t10 = t;
                        if (t50 < 0.0f && a >= 0.50f * mag) t50 = t;
                        if (t90 < 0.0f && a >= 0.90f * mag) t90 = t;
                    }
                }
                const float overPct = (fabsf(ssDeg) > 0.02f) ? (peak - fabsf(ssDeg)) / fabsf(ssDeg) * 100.0f : 0.0f;
                const float band = fmaxf(0.02f * mag, 0.05f);
                float settleMs = totalMs;
                for (uint16_t i = n; i > 0; --i)
                {
                    if (fabsf(stepBuf[i - 1].angleCentiDeg / 100.0f - ssDeg) > band)
                    {
                        settleMs = (i < n) ? static_cast<float>(stepBuf[i].timeMs) : totalMs;
                        break;
                    }
                }

                printf("xstep begin: n=%u total=%.0fms decim=%d delta=%.2fdeg cap=%.2fA vel=%.2frad/s%s\n",
                       static_cast<unsigned>(n), totalMs, decim, deltaDeg, capA, velRate,
                       stepAborted ? " aborted=1" : "");
                printf("xstep cols: t_ms angle_cdeg vel_mrads iq_ma target_cdeg\n");
                for (uint16_t i = 0; i < n; ++i)
                {
                    printf("%d %d %d %d %d\n",
                           stepBuf[i].timeMs,
                           stepBuf[i].angleCentiDeg,
                           stepBuf[i].velocityMilli,
                           stepBuf[i].currentMilli,
                           stepBuf[i].targetCentiDeg);
                }
                printf("xstep end\n");
                printf("xstep: ss=%.2fdeg err=%+.2fdeg overshoot=%+.1f%% t10=%.0f t50=%.0f t90=%.0f settle2=%.0fms (motor off, gripper suspended; !START to resume)\n",
                       ssDeg, ssDeg - deltaDeg, overPct, t10, t50, t90, settleMs);
                break;
            }
            case 'd':
                motor.P_angle.D = value;
                printf("angle D=%.4f\n", value);
                break;
            case 'f':
                motor.PID_velocity.D = value;
                printf("vel D=%.4f\n", value);
                break;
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
                printf("foc: mtgt=%.3f sp=%.3f vsp=%.3f ffs=%.3f | vlim=%.3f plim=%.3f ilim=%.3f cap=%.2f raw=%u\n",
                       motor.target,
                       motor.shaft_angle_sp,
                       motor.shaft_velocity_sp,
                       motor.feed_forward_velocity,
                       motor.velocity_limit,
                       motor.P_angle.limit,
                       motor.current_limit,
                       picker::gripper::config().maxCurrentA,
                       static_cast<unsigned>(encoder.lastRaw()));
                printf("foc2: dir=%d zel=%.3f pp=%d status=%d en=%d lpfA=%.3f\n",
                       static_cast<int>(motor.sensor_direction),
                       motor.zero_electric_angle,
                       motor.pole_pairs,
                       static_cast<int>(motor.motor_status),
                       motor.enabled ? 1 : 0,
                       motor.LPF_angle.Tf);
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
            case 'm':
            {
                // Runtime switch for the modulation strategy.
                //   centred (1): phases ride on a rail/2 offset, so a resting motor
                //     still sits at rail/(2*Vdc) duty and the low-side window shrinks
                //     as the rail rises. At a 12 V rail that is 50 % duty, and the
                //     sampler reads garbage there - measured, id swung +/-1 A at rest.
                //   clamped (0): lowest phase pulled to 0 V, so at rest all three sit
                //     at 0 V and the window is the whole period on any rail.
                const bool centred = value != 0.0f;
                motor.modulation_centered = centred ? 1 : 0;
                printf("modulation: %s | resting duty %.1f%% | window %.1f us\n",
                       centred ? "centred" : "min-phase clamp",
                       100.0f * (centred ? driver.voltage_limit / (2.0f * driver.voltage_power_supply) : 0.0f),
                       centred
                           ? (1.0f - driver.voltage_limit / (2.0f * driver.voltage_power_supply)) * 50.0f
                           : 50.0f);
                break;
            }
            case 'b':
            {
                // Sets driver.voltage_limit: the clamp setPwm() applies to each phase,
                // and the source of SVPWM's centring offset. Also re-derives the Uq
                // ceiling, since that is rail/sqrt(3) - never a fixed number.
                const float cap = (value > 0.0f && value <= driver.voltage_power_supply)
                                      ? value
                                      : driver.voltage_limit;
                driver.voltage_limit = cap;
                motor.updateVoltageLimit(cap / 1.7320508f);
                printf("rail %.2fV -> resting duty %.1f%% | window %.1f us | uq ceiling %.2fV\n",
                       cap,
                       100.0f * (motor.modulation_centered ? cap / (2.0f * driver.voltage_power_supply) : 0.0f),
                       motor.modulation_centered
                           ? (1.0f - cap / (2.0f * driver.voltage_power_supply)) * 50.0f
                           : 50.0f,
                       cap / 1.7320508f);
                break;
            }
            case 'H':
            {
                // Streams the bridge's actual three-phase duty cycles for a serial
                // plotter, one frame every 10 ms as bare numbers so the plotter's
                // per-column parser can take them directly:
                //   12.3,45.6,78.9
                // Values are percentages of the rail. H1 starts, H0 stops. Purely an
                // observation command - it drives nothing and changes no state, so it
                // can run while the motor is closed-loop spinning.
                if (value > 0.0f)
                {
                    waveLastAngle = motor.electrical_angle;
                    waveAngleAccum = 0.0f;
                    waveFill = 0;
                    waveReady = false;
                    waveActive = true;
                    printf("wave on (%s)\n",
                           motor.modulation_centered ? "centred" : "min-phase clamp");
                }
                else
                {
                    waveActive = false;
                    printf("wave off\n");
                }
                break;
            }
            case 'E':
                printf("enc: reads=%lu rejected=%lu jump=%lu parity=%lu raw=%u magnet=%d\n",
                       static_cast<unsigned long>(encoder.readCalls()),
                       static_cast<unsigned long>(encoder.rejectedFrames()),
                       static_cast<unsigned long>(encoder.jumpRejects()),
                       static_cast<unsigned long>(encoder.parityErrors()),
                       static_cast<unsigned>(encoder.lastRaw()),
                       encoder.magnetMissing() ? 1 : 0);
                break;
            case 'O':
            {
                // Calibration state. A wrong offset shows up as a standing current at
                // rest that the d-axis integrator then fights forever.
                const PhaseCurrent_s amps = currentSense.getPhaseCurrents();
                printf("offset: ia=%.4fA ib=%.4fA | live ia=%.4f ib=%.4f | gain %.4f\n",
                       currentSense.offset_ia, currentSense.offset_ib, amps.a, amps.b,
                       currentSense.gain_a);
                break;
            }
            case 'l':
                {
                    // Caps the Uq command. Assigning the member alone does nothing:
                    // the library caches the limit inside PID_current_q/d at init(),
                    // and only updateVoltageLimit() pushes a new value down to them.
                    //
                    // Ceiling is the SVPWM linear range under the current rail.
                    // Beyond it the waveform flattens instead of producing more
                    // voltage, and the d-axis integrates the mismatch until it rails.
                    const float ceiling = driver.voltage_limit / 1.7320508f;
                    const float cap = (value > 0.0f && value <= ceiling) ? value : motor.voltage_limit;
                    motor.updateVoltageLimit(cap);
                    printf("ulim=%.2fV (linear ceiling under %.2fV rail is %.2fV) -> iq PID %.2fV\n",
                           motor.voltage_limit, driver.voltage_limit, ceiling, motor.PID_current_q.limit);
                    break;
                }
            case 'j':
                {
                    if (value <= 0.0f)
                    {
                        printf("ilim=%.2fA saved=%.2fA (ceiling 1.00A, j<A> persists)\n",
                               picker::gripper::config().maxCurrentA,
                               picker::gripper::persistedMaxCurrent());
                        break;
                    }
                    const bool saved = picker::gripper::setMaxCurrentPersistent(value);
                    const float applied = picker::gripper::config().maxCurrentA;
                    motor.updateCurrentLimit(applied);
                    printf("ilim=%.2fA saved=%d -> velocity PID limit %.2fA\n",
                           applied, saved ? 1 : 0, motor.PID_velocity.limit);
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
                printf("mode: ulim=%.2fV ilim=%.2fA (live) cap=%.2fA (cfg) pidlim=%.2fA vlim=%.2f | velP=%.4f velI=%.4f velD=%.4f lpf=%.4f ramp=%.0f | angP=%.3f angLim=%.2f\n",
                       motor.voltage_limit,
                       motor.current_limit,
                       picker::gripper::config().maxCurrentA,
                       motor.PID_velocity.limit,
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
                const int result = motor.characteriseMotor(kUqLimit);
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
                printf("e v t x X j n p i k d f s | M=mode T=trace A=dump C=cursense r F g L W P S D U m b O h\n");
                break;
            default:
                break;
        }
    }

    void pickerEnableMotor()
    {
        motorEnabled = true;
        motor.enable();
    }

    void pickerDisableMotor()
    {
        motorEnabled = false;
        motor.disable();
        motor.current.q = 0.0f;
        motor.current.d = 0.0f;
    }

    void pickerHoldPosition()
    {
        applyMode(MotionControlType::angle);
        targetValue = motor.shaft_angle;
    }

    void pickerMoveToAngleRad(float _shaftTargetRad)
    {
        applyMode(MotionControlType::angle);
        targetValue = _shaftTargetRad;
    }

    void pickerApplyLimits(float _currentLimitA, float _velocityLimitRadS)
    {
        // Single choke point for every stage limit: home 0.70A and the idle
        // break-free 1.0A are constants, so a maxcur lowered below them must clamp
        // here instead of relying on the FOC loop to catch it one period later.
        motor.updateCurrentLimit(fminf(_currentLimitA, picker::gripper::config().maxCurrentA));
        motor.updateVelocityLimit(_velocityLimitRadS);
    }

    float pickerMotorAngleRad()
    {
        return motor.shaft_angle;
    }

    float pickerMotorVelocityRadS()
    {
        return motor.shaft_velocity;
    }

    float pickerMotorCurrentA()
    {
        return motorEnabled ? motor.current.q : 0.0f;
    }

    float pickerBoardTemperatureC()
    {
        return picker::power::temperatureC();
    }

    float pickerBusVolts()
    {
        return picker::power::busVolts();
    }

    bool pickerDriverFault();

    constexpr const char* kFocRecordNamespace = "picker_foc";
    constexpr const char* kFocRecordKey = "zero";
    constexpr uint32_t kFocRecordMagic = 0x32434650u;
    constexpr uint8_t kFocRecordVersion = 3;
    constexpr uint8_t kFocCsSwapped = 0x01;
    constexpr uint8_t kFocCsInvertA = 0x02;
    constexpr uint8_t kFocCsInvertB = 0x04;
    constexpr float kFocCalibrationMinBusVolts = 10.0f;
    constexpr float kCurrentSenseProbeVolts = 3.0f;

    struct FocRecord
    {
        uint32_t magic;
        float zeroElectricAngle;
        int8_t direction;
        int8_t polePairs;
        uint8_t csFlags;
        uint8_t version;
    };

    bool currentSenseAligned = false;
    uint8_t currentSenseFlags = 0;

    bool focRecordValid(const FocRecord& _record)
    {
        const uint8_t knownFlags = kFocCsSwapped | kFocCsInvertA | kFocCsInvertB;
        return _record.magic == kFocRecordMagic &&
               _record.version == kFocRecordVersion &&
               _record.polePairs == static_cast<int8_t>(kPolePairs) &&
               std::isfinite(_record.zeroElectricAngle) &&
               (_record.direction == static_cast<int8_t>(Direction::CW) ||
                _record.direction == static_cast<int8_t>(Direction::CCW)) &&
               (_record.csFlags & ~knownFlags) == 0;
    }

    bool loadFocRecord(FocRecord& _record)
    {
        nvs_handle_t handle = 0;
        if (nvs_open(kFocRecordNamespace, NVS_READONLY, &handle) != ESP_OK)
        {
            return false;
        }
        FocRecord record = {};
        size_t size = sizeof(record);
        const esp_err_t err = nvs_get_blob(handle, kFocRecordKey, &record, &size);
        nvs_close(handle);
        if (err != ESP_OK || size != sizeof(record) || !focRecordValid(record))
        {
            return false;
        }
        _record = record;
        return true;
    }

    bool saveFocRecord(float _zeroRad, Direction _direction, uint8_t _csFlags)
    {
        nvs_handle_t handle = 0;
        if (nvs_open(kFocRecordNamespace, NVS_READWRITE, &handle) != ESP_OK)
        {
            return false;
        }
        FocRecord record = {};
        record.magic = kFocRecordMagic;
        record.zeroElectricAngle = _zeroRad;
        record.direction = static_cast<int8_t>(_direction);
        record.polePairs = static_cast<int8_t>(kPolePairs);
        record.csFlags = _csFlags;
        record.version = kFocRecordVersion;
        const esp_err_t setErr = nvs_set_blob(handle, kFocRecordKey, &record, sizeof(record));
        const esp_err_t commitErr = (setErr == ESP_OK) ? nvs_commit(handle) : setErr;
        nvs_close(handle);
        return commitErr == ESP_OK;
    }

    void eraseFocRecord()
    {
        nvs_handle_t handle = 0;
        if (nvs_open(kFocRecordNamespace, NVS_READWRITE, &handle) != ESP_OK)
        {
            return;
        }
        nvs_erase_key(handle, kFocRecordKey);
        nvs_commit(handle);
        nvs_close(handle);
    }

    void applyCurrentSenseFlags(uint8_t _flags)
    {
        if (!currentSense.initialized)
        {
            return;
        }
        currentSense.skip_align = true;
        if ((_flags & kFocCsSwapped) != 0)
        {
            const int pinA = currentSense.pinA;
            currentSense.pinA = currentSense.pinB;
            currentSense.pinB = pinA;
            const float offsetA = currentSense.offset_ia;
            currentSense.offset_ia = currentSense.offset_ib;
            currentSense.offset_ib = offsetA;
            const float gainA = currentSense.gain_a;
            currentSense.gain_a = currentSense.gain_b;
            currentSense.gain_b = gainA;
        }
        if ((_flags & kFocCsInvertA) != 0)
        {
            currentSense.gain_a = -currentSense.gain_a;
        }
        if ((_flags & kFocCsInvertB) != 0)
        {
            currentSense.gain_b = -currentSense.gain_b;
        }
    }

    bool sampleDrivenCurrents(float _phaseAVolts,
                              float _phaseBVolts,
                              float _phaseCVolts,
                              uint32_t _settleMs,
                              float& _currentA,
                              float& _currentB)
    {
        driver.setPwm(_phaseAVolts, _phaseBVolts, _phaseCVolts);
        for (uint32_t waited = 0; waited < _settleMs;)
        {
            if (picker::link::abortRequested())
            {
                driver.setPwm(0.0f, 0.0f, 0.0f);
                return false;
            }
            const uint32_t step = (_settleMs - waited > 20) ? 20 : (_settleMs - waited);
            vTaskDelay(pdMS_TO_TICKS(step));
            waited += step;
        }
        float sumA = 0.0f;
        float sumB = 0.0f;
        int count = 0;
        for (int i = 0; i < 24; ++i)
        {
            if (picker::link::abortRequested())
            {
                driver.setPwm(0.0f, 0.0f, 0.0f);
                return false;
            }
            const PhaseCurrent_s sample = currentSense.getPhaseCurrents();
            if (!std::isfinite(sample.a) || !std::isfinite(sample.b))
            {
                driver.setPwm(0.0f, 0.0f, 0.0f);
                return false;
            }
            sumA += sample.a;
            sumB += sample.b;
            ++count;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        driver.setPwm(0.0f, 0.0f, 0.0f);
        _currentA = sumA / static_cast<float>(count);
        _currentB = sumB / static_cast<float>(count);
        return true;
    }

    picker::gripper::FocResult ensureCurrentSenseAligned()
    {
        using picker::gripper::FocResult;
        if (!currentSense.initialized)
        {
            currentSenseAligned = true;
            currentSenseFlags = 0;
            return FocResult::ok;
        }
        if (currentSenseAligned)
        {
            currentSense.skip_align = true;
            return FocResult::ok;
        }
        if (picker::link::abortRequested())
        {
            return FocResult::aborted;
        }

        const int savedPinA = currentSense.pinA;
        const int savedPinB = currentSense.pinB;
        const float savedGainA = currentSense.gain_a;
        const float savedGainB = currentSense.gain_b;
        const float savedOffsetA = currentSense.offset_ia;
        const float savedOffsetB = currentSense.offset_ib;
        auto restore = [&]()
        {
            currentSense.pinA = savedPinA;
            currentSense.pinB = savedPinB;
            currentSense.gain_a = savedGainA;
            currentSense.gain_b = savedGainB;
            currentSense.offset_ia = savedOffsetA;
            currentSense.offset_ib = savedOffsetB;
            currentSense.skip_align = false;
        };

        pickerEnableMotor();
        vTaskDelay(pdMS_TO_TICKS(20));
        float phaseACurrentA = 0.0f;
        float phaseACurrentB = 0.0f;
        bool ok = sampleDrivenCurrents(kCurrentSenseProbeVolts, 0.0f, 0.0f, 500,
                                       phaseACurrentA, phaseACurrentB);
        pickerDisableMotor();
        if (picker::link::abortRequested())
        {
            restore();
            return FocResult::aborted;
        }
        const float absPhaseA = fabsf(phaseACurrentA);
        const float absPhaseB = fabsf(phaseACurrentB);
        const float peakPhaseA = fmaxf(absPhaseA, absPhaseB);
        const float lowPhaseA = fminf(absPhaseA, absPhaseB);
        if (!ok || !std::isfinite(peakPhaseA) || !std::isfinite(lowPhaseA) ||
            peakPhaseA < 0.10f || peakPhaseA < 1.5f * lowPhaseA)
        {
            restore();
            ESP_LOGW(kTag, "foc current sense phase A failed: a=%.3f b=%.3f",
                     static_cast<double>(phaseACurrentA),
                     static_cast<double>(phaseACurrentB));
            return FocResult::currentSense;
        }

        const bool swapped = absPhaseB > absPhaseA;
        const float drivenPhaseA = swapped ? phaseACurrentB : phaseACurrentA;
        if (swapped)
        {
            currentSense.pinA = savedPinB;
            currentSense.pinB = savedPinA;
            currentSense.offset_ia = savedOffsetB;
            currentSense.offset_ib = savedOffsetA;
            currentSense.gain_a = savedGainB;
            currentSense.gain_b = savedGainA;
        }
        const bool invertA = drivenPhaseA < 0.0f;
        if (invertA)
        {
            currentSense.gain_a = -currentSense.gain_a;
        }

        if (picker::link::abortRequested())
        {
            restore();
            return FocResult::aborted;
        }
        pickerEnableMotor();
        vTaskDelay(pdMS_TO_TICKS(20));
        float phaseBCurrentA = 0.0f;
        float phaseBCurrentB = 0.0f;
        ok = sampleDrivenCurrents(0.0f, kCurrentSenseProbeVolts, 0.0f, 500,
                                  phaseBCurrentA, phaseBCurrentB);
        pickerDisableMotor();
        if (picker::link::abortRequested())
        {
            restore();
            return FocResult::aborted;
        }
        const float absPhaseBDriven = fabsf(phaseBCurrentB);
        const float absPhaseAOther = fabsf(phaseBCurrentA);
        const float peakPhaseB = fmaxf(absPhaseBDriven, absPhaseAOther);
        const float lowPhaseB = fminf(absPhaseBDriven, absPhaseAOther);
        if (!ok || !std::isfinite(peakPhaseB) || !std::isfinite(lowPhaseB) ||
            peakPhaseB < 0.10f || peakPhaseB < 1.5f * lowPhaseB ||
            absPhaseBDriven < absPhaseAOther)
        {
            restore();
            ESP_LOGW(kTag, "foc current sense phase B failed: a=%.3f b=%.3f",
                     static_cast<double>(phaseBCurrentA),
                     static_cast<double>(phaseBCurrentB));
            return FocResult::currentSense;
        }
        const bool invertB = phaseBCurrentB < 0.0f;
        if (invertB)
        {
            currentSense.gain_b = -currentSense.gain_b;
        }

        const uint8_t flags = static_cast<uint8_t>(
            (swapped ? kFocCsSwapped : 0) |
            (invertA ? kFocCsInvertA : 0) |
            (invertB ? kFocCsInvertB : 0));
        const bool pinsValid =
            ((currentSense.pinA == static_cast<int>(kPinCurrentA) &&
              currentSense.pinB == static_cast<int>(kPinCurrentB)) ||
             (currentSense.pinA == static_cast<int>(kPinCurrentB) &&
              currentSense.pinB == static_cast<int>(kPinCurrentA)));
        const bool gainsValid =
            std::isfinite(currentSense.gain_a) && std::isfinite(currentSense.gain_b) &&
            fabsf(fabsf(currentSense.gain_a) - fabsf(savedGainA)) <= 1e-3f &&
            fabsf(fabsf(currentSense.gain_b) - fabsf(savedGainB)) <= 1e-3f;
        if (!pinsValid || !gainsValid)
        {
            restore();
            ESP_LOGW(kTag, "foc current sense mapping invalid: pinA=%d pinB=%d gainA=%.4f gainB=%.4f",
                     currentSense.pinA,
                     currentSense.pinB,
                     static_cast<double>(currentSense.gain_a),
                     static_cast<double>(currentSense.gain_b));
            return FocResult::currentSense;
        }

        currentSense.skip_align = true;
        currentSenseAligned = true;
        currentSenseFlags = flags;
        ESP_LOGI(kTag,
                 "foc current sense aligned: swap=%d invA=%d invB=%d flags=0x%02X pinA=%d pinB=%d "
                 "gainA=%.4f gainB=%.4f driveA=%.3f,%.3f driveB=%.3f,%.3f",
                 swapped ? 1 : 0,
                 invertA ? 1 : 0,
                 invertB ? 1 : 0,
                 static_cast<unsigned>(flags),
                 currentSense.pinA,
                 currentSense.pinB,
                 static_cast<double>(currentSense.gain_a),
                 static_cast<double>(currentSense.gain_b),
                 static_cast<double>(phaseACurrentA),
                 static_cast<double>(phaseACurrentB),
                 static_cast<double>(phaseBCurrentA),
                 static_cast<double>(phaseBCurrentB));
        return FocResult::ok;
    }

    picker::gripper::FocResult pickerRunFocCalibration()
    {
        using picker::gripper::FocResult;
        const float bus = picker::power::busVolts();
        if (!std::isfinite(bus) || bus < kFocCalibrationMinBusVolts)
        {
            ESP_LOGW(kTag, "foc calibration refused: bus=%.1f V", static_cast<double>(bus));
            return FocResult::noSupply;
        }
        if (picker::link::abortRequested())
        {
            return FocResult::aborted;
        }

        loopPaused = true;
        vTaskDelay(pdMS_TO_TICKS(20));
        pickerDisableMotor();
        picker::led::setManual(0, 180, 230);

        eraseFocRecord();
        motor.motor_status = FOCMotorStatus::motor_calibrating;
        motor.zero_electric_angle = NOT_SET;
        motor.sensor_direction = Direction::UNKNOWN;

        FocResult result = ensureCurrentSenseAligned();
        if (result == FocResult::ok && picker::link::abortRequested())
        {
            result = FocResult::aborted;
        }
        if (result == FocResult::ok)
        {
            pickerEnableMotor();
            const int initResult = motor.initFOC();
            pickerDisableMotor();
            if (picker::link::abortRequested())
            {
                result = FocResult::aborted;
            }
            else if (initResult != 1 ||
                     motor.zero_electric_angle == NOT_SET ||
                     motor.sensor_direction == Direction::UNKNOWN)
            {
                result = FocResult::notTracking;
            }
            else
            {
                encoder.update();
                motor.shaft_angle = motor.shaftAngle();
                motor.shaft_velocity = 0.0f;
                if (!saveFocRecord(motor.zero_electric_angle,
                                   motor.sensor_direction,
                                   currentSenseFlags))
                {
                    result = FocResult::storeFailed;
                }
            }
        }

        if (result != FocResult::ok)
        {
            eraseFocRecord();
            motor.motor_status = FOCMotorStatus::motor_calib_failed;
            motor.zero_electric_angle = NOT_SET;
            motor.sensor_direction = Direction::UNKNOWN;
        }

        loopPaused = false;
        picker::led::setAuto();
        ESP_LOGI(kTag, "foc calibrate result=%u zero=%.4f rad dir=%d bus=%.1f V",
                 static_cast<unsigned>(result),
                 static_cast<double>(motor.zero_electric_angle),
                 static_cast<int>(motor.sensor_direction),
                 static_cast<double>(bus));
        return result;
    }

    picker::led::Reason ledReason(picker::gripper::BlockReason _reason)
    {
        switch (_reason)
        {
            case picker::gripper::BlockReason::noSupply:
                return picker::led::Reason::noSupply;
            case picker::gripper::BlockReason::driverFault:
                return picker::led::Reason::driverFault;
            case picker::gripper::BlockReason::overtemperature:
                return picker::led::Reason::overtemperature;
            case picker::gripper::BlockReason::encoder:
                return picker::led::Reason::encoder;
            case picker::gripper::BlockReason::notCalibrated:
                return picker::led::Reason::notCalibrated;
            case picker::gripper::BlockReason::none:
            default:
                return picker::led::Reason::none;
        }
    }

    constexpr uint8_t kTelemetryStatusType = 0x01;
    constexpr uint8_t kTelemetryAttitudeType = 0x02;
    constexpr uint8_t kTelemetrySyncType = 0x03;
    constexpr uint8_t kTelemetryLedType = 0x04;
    constexpr size_t kTelemetryFrameBytes = 18;
    constexpr size_t kTelemetrySyncBytes = 8;
    constexpr size_t kTelemetryLedHeaderBytes = 5;
    constexpr size_t kTelemetryLedMaxCount = 64;
    constexpr size_t kTelemetryLedMaxBytes = kTelemetryLedHeaderBytes + kTelemetryLedMaxCount * 3;
    constexpr uint32_t kTelemetrySyncPeriodUs = 1000000;
    constexpr uint32_t kTelemetryLedPeriodUs = 50000;
    constexpr float kGravityMs2 = 9.80665f;
    constexpr uint8_t kFlagCalibrated = 0x01;
    constexpr uint8_t kFlagFocReady = 0x02;
    constexpr uint8_t kFlagBlocked = 0x04;
    constexpr uint8_t kFlagImuValid = 0x08;

    void writeU16Le(uint8_t* _out, uint16_t _value)
    {
        _out[0] = static_cast<uint8_t>(_value & 0xFF);
        _out[1] = static_cast<uint8_t>(_value >> 8);
    }

    void writeU32Le(uint8_t* _out, uint32_t _value)
    {
        _out[0] = static_cast<uint8_t>(_value & 0xFF);
        _out[1] = static_cast<uint8_t>((_value >> 8) & 0xFF);
        _out[2] = static_cast<uint8_t>((_value >> 16) & 0xFF);
        _out[3] = static_cast<uint8_t>((_value >> 24) & 0xFF);
    }

    void writeI16Le(uint8_t* _out, int16_t _value)
    {
        writeU16Le(_out, static_cast<uint16_t>(_value));
    }

    uint16_t scaleUnsigned(float _value, float _scale)
    {
        const float scaled = _value * _scale;
        if (!(scaled > 0.0f))
        {
            return 0;
        }
        if (scaled > 65535.0f)
        {
            return 65535;
        }
        return static_cast<uint16_t>(lroundf(scaled));
    }

    int16_t scaleSigned(float _value, float _scale)
    {
        const float scaled = _value * _scale;
        if (scaled != scaled)
        {
            return 0;
        }
        if (scaled > 32767.0f)
        {
            return 32767;
        }
        if (scaled < -32768.0f)
        {
            return -32768;
        }
        return static_cast<int16_t>(lroundf(scaled));
    }

    uint8_t telemetryFlags(const picker::gripper::Status& _status)
    {
        uint8_t flags = 0;
        if (picker::gripper::isCalibrated())
        {
            flags |= kFlagCalibrated;
        }
        if (picker::gripper::isFocReady())
        {
            flags |= kFlagFocReady;
        }
        if (_status.block != picker::gripper::BlockReason::none)
        {
            flags |= kFlagBlocked;
        }
        const picker::imu::Sample attitude = picker::imu::sample();
        if (picker::imu::isPresent() && attitude.valid)
        {
            flags |= kFlagImuValid;
        }
        return flags;
    }

    void writeTelemetryHeader(uint8_t* _frame, uint8_t _type, uint8_t _seq, uint32_t _uptimeMs)
    {
        _frame[0] = _type;
        _frame[1] = _seq;
        writeU16Le(_frame + 2, static_cast<uint16_t>(_uptimeMs & 0xFFFF));
    }

    void buildStatusFrame(uint8_t* _frame, uint8_t _seq, uint32_t _uptimeMs)
    {
        const picker::gripper::Status status = picker::gripper::status();
        const float forceN = picker::gripper::forceNewton(status.currentA);
        const float busV = picker::power::busValid() ? picker::power::busVolts() : 0.0f;
        writeTelemetryHeader(_frame, kTelemetryStatusType, _seq, _uptimeMs);
        _frame[4] = static_cast<uint8_t>((static_cast<uint8_t>(status.state) & 0x0F) |
                                         ((static_cast<uint8_t>(status.object) & 0x0F) << 4));
        _frame[5] = telemetryFlags(status);
        _frame[6] = static_cast<uint8_t>(status.fault);
        _frame[7] = static_cast<uint8_t>(status.block);
        writeU16Le(_frame + 8, scaleUnsigned(status.openingPercent, 100.0f));
        writeI16Le(_frame + 10, scaleSigned(status.currentA, 1000.0f));
        writeU16Le(_frame + 12, scaleUnsigned(forceN, 100.0f));
        writeU16Le(_frame + 14, scaleUnsigned(busV, 1000.0f));
        writeI16Le(_frame + 16, scaleSigned(status.temperatureC, 100.0f));
    }

    void buildAttitudeFrame(uint8_t* _frame, uint8_t _seq, uint32_t _uptimeMs)
    {
        const picker::imu::Sample attitude = picker::imu::sample();
        writeTelemetryHeader(_frame, kTelemetryAttitudeType, _seq, _uptimeMs);
        writeI16Le(_frame + 4, scaleSigned(attitude.rollDeg, 100.0f));
        writeI16Le(_frame + 6, scaleSigned(attitude.pitchDeg, 100.0f));
        writeI16Le(_frame + 8, scaleSigned(attitude.yawDeg, 100.0f));
        writeI16Le(_frame + 10, scaleSigned(attitude.gyroDps[0], 10.0f));
        writeI16Le(_frame + 12, scaleSigned(attitude.gyroDps[1], 10.0f));
        writeI16Le(_frame + 14, scaleSigned(attitude.gyroDps[2], 10.0f));
        const float accelMagMs2 = sqrtf(attitude.accelG[0] * attitude.accelG[0] +
                                        attitude.accelG[1] * attitude.accelG[1] +
                                        attitude.accelG[2] * attitude.accelG[2]) * kGravityMs2;
        writeU16Le(_frame + 16, scaleUnsigned(accelMagMs2, 100.0f));
    }

    void buildSyncFrame(uint8_t* _frame, uint8_t _seq, uint32_t _uptimeMs)
    {
        const picker::gripper::Status status = picker::gripper::status();
        _frame[0] = kTelemetrySyncType;
        _frame[1] = _seq;
        writeU32Le(_frame + 2, _uptimeMs);
        _frame[6] = picker::ble::streamHz();
        _frame[7] = telemetryFlags(status);
    }

    size_t buildLedFrame(uint8_t* _frame, uint8_t _seq, uint32_t _uptimeMs)
    {
        const uint16_t copied = picker::led::readFrame(_frame + kTelemetryLedHeaderBytes,
                                                       static_cast<uint16_t>(kTelemetryLedMaxCount));
        if (copied == 0)
        {
            return 0;
        }
        writeTelemetryHeader(_frame, kTelemetryLedType, _seq, _uptimeMs);
        _frame[4] = static_cast<uint8_t>(copied);
        return kTelemetryLedHeaderBytes + static_cast<size_t>(copied) * 3;
    }

    void pickerTask(void*)
    {
        picker::gripper::State lastState = picker::gripper::State::disabled;
        picker::gripper::ObjectStatus lastObject = picker::gripper::ObjectStatus::atTarget;
        picker::gripper::FaultCode lastFault = picker::gripper::FaultCode::none;
        uint8_t statusSeq = 0;
        uint8_t attitudeSeq = 0;
        uint8_t syncSeq = 0;
        uint8_t ledSeq = 0;
        uint8_t lastStreamHz = 0;
        uint32_t statusNextUs = 0;
        uint32_t attitudeNextUs = 0;
        uint32_t syncNextUs = 0;
        uint32_t ledNextUs = 0;

        while (true)
        {
            picker::gripper::update();
            picker::imu::poll();
            picker::power::poll();
            picker::can::poll();

            if (picker::can::silenceExpired())
            {
                const picker::gripper::Status moving = picker::gripper::status();
                const bool isMoving = moving.state == picker::gripper::State::closing ||
                                      moving.state == picker::gripper::State::opening;
                picker::can::disarmSilence();
                if (isMoving)
                {
                    ESP_LOGW(kTag, "can silent while moving: faulting");
                    picker::gripper::reportFault(picker::gripper::FaultCode::commandTimeout);
                }
            }

            const picker::gripper::Status live = picker::gripper::status();
            if (live.state != lastState || live.object != lastObject || live.fault != lastFault)
            {
                lastState = live.state;
                lastObject = live.object;
                lastFault = live.fault;
                picker::can::sendStatusEvent();
            }
            if (!picker::led::isManual())
            {
                if (live.block == picker::gripper::BlockReason::notCalibrated)
                {
                    // Not a failure: the unit has simply never been commissioned, and
                    // the only thing it can do is answer the calibration command. That
                    // reads as its own mode instead of a fault blink code.
                    picker::led::setMode(picker::led::Mode::setup);
                }
                else if (live.block != picker::gripper::BlockReason::none)
                {
                    picker::led::setMode(picker::led::Mode::blocked, ledReason(live.block));
                }
                else
                {
                    switch (live.state)
                    {
                        case picker::gripper::State::disabled:
                            picker::led::setMode(picker::led::Mode::standby);
                            break;
                        case picker::gripper::State::idle:
                            picker::led::setMode(picker::led::Mode::idle);
                            break;
                        case picker::gripper::State::closing:
                        case picker::gripper::State::opening:
                            picker::led::setMode(picker::led::Mode::moving);
                            break;
                        case picker::gripper::State::contact:
                        case picker::gripper::State::holding:
                            picker::led::setMode(picker::led::Mode::holding);
                            break;
                        case picker::gripper::State::fault:
                            picker::led::setMode(picker::led::Mode::fault);
                            break;
                    }
                }
            }
            picker::led::setProgress(live.openingPercent);

            const uint32_t telemetryNowUs = static_cast<uint32_t>(esp_timer_get_time());
            const uint32_t telemetryNowMs = telemetryNowUs / 1000;
            const uint8_t streamHzNow = picker::ble::streamHz();
            if (streamHzNow == 0)
            {
                lastStreamHz = 0;
                statusNextUs = 0;
                attitudeNextUs = 0;
                syncNextUs = 0;
                ledNextUs = 0;
            }
            else
            {
                const uint32_t periodUs = 1000000u / streamHzNow;
                const uint32_t ledPeriodUs = (periodUs > kTelemetryLedPeriodUs) ? periodUs : kTelemetryLedPeriodUs;
                if (streamHzNow != lastStreamHz)
                {
                    lastStreamHz = streamHzNow;
                    statusNextUs = telemetryNowUs;
                    attitudeNextUs = telemetryNowUs;
                    syncNextUs = telemetryNowUs;
                    ledNextUs = telemetryNowUs;
                }
                if (static_cast<int32_t>(telemetryNowUs - statusNextUs) >= 0)
                {
                    statusNextUs += periodUs;
                    if (static_cast<int32_t>(telemetryNowUs - statusNextUs) > static_cast<int32_t>(periodUs * 4))
                    {
                        statusNextUs = telemetryNowUs + periodUs;
                    }
                    uint8_t frame[kTelemetryFrameBytes] = {};
                    buildStatusFrame(frame, statusSeq, telemetryNowMs);
                    ++statusSeq;
                    picker::ble::sendTelemetry(frame, sizeof(frame));
                }
                if (static_cast<int32_t>(telemetryNowUs - attitudeNextUs) >= 0)
                {
                    attitudeNextUs += periodUs;
                    if (static_cast<int32_t>(telemetryNowUs - attitudeNextUs) > static_cast<int32_t>(periodUs * 4))
                    {
                        attitudeNextUs = telemetryNowUs + periodUs;
                    }
                    uint8_t frame[kTelemetryFrameBytes] = {};
                    buildAttitudeFrame(frame, attitudeSeq, telemetryNowMs);
                    ++attitudeSeq;
                    picker::ble::sendTelemetry(frame, sizeof(frame));
                }
                if (static_cast<int32_t>(telemetryNowUs - syncNextUs) >= 0)
                {
                    syncNextUs += kTelemetrySyncPeriodUs;
                    if (static_cast<int32_t>(telemetryNowUs - syncNextUs) > static_cast<int32_t>(kTelemetrySyncPeriodUs * 4))
                    {
                        syncNextUs = telemetryNowUs + kTelemetrySyncPeriodUs;
                    }
                    uint8_t frame[kTelemetrySyncBytes] = {};
                    buildSyncFrame(frame, syncSeq, telemetryNowMs);
                    ++syncSeq;
                    picker::ble::sendTelemetry(frame, sizeof(frame));
                }
                if (static_cast<int32_t>(telemetryNowUs - ledNextUs) >= 0)
                {
                    ledNextUs += ledPeriodUs;
                    if (static_cast<int32_t>(telemetryNowUs - ledNextUs) > static_cast<int32_t>(ledPeriodUs * 4))
                    {
                        ledNextUs = telemetryNowUs + ledPeriodUs;
                    }
                    uint8_t frame[kTelemetryLedMaxBytes] = {};
                    const size_t length = buildLedFrame(frame, ledSeq, telemetryNowMs);
                    if (length > 0)
                    {
                        ++ledSeq;
                        picker::ble::sendTelemetry(frame, length);
                    }
                }
            }

            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    uint8_t readDipValue()
    {
        gpio_config_t config = {};
        config.pin_bit_mask = (1ULL << kPinDip1) | (1ULL << kPinDip2) | (1ULL << kPinDip4);
        config.mode = GPIO_MODE_INPUT;
        config.pull_up_en = GPIO_PULLUP_ENABLE;
        config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        config.intr_type = GPIO_INTR_DISABLE;
        gpio_config(&config);
        vTaskDelay(pdMS_TO_TICKS(5));

        uint8_t value = 0;
        if (gpio_get_level(kPinDip1) == 0)
        {
            value |= 0x01;
        }
        if (gpio_get_level(kPinDip2) == 0)
        {
            value |= 0x02;
        }
        if (gpio_get_level(kPinDip4) == 0)
        {
            value |= 0x04;
        }
        return value;
    }

    bool pickerDriverFault()
    {
        return gpio_get_level(kPinNFault) == 0;
    }

    void pickerUartSink(const char* _line)
    {
        printf("%s\n", _line);
    }

    void pickerRespond(const char* _line)
    {
        picker::link::respond(_line);
    }

    void pickerDebugLine(const char* _line)
    {
        char line[64];
        snprintf(line, sizeof(line), "%s", _line);
        handleLine(line);
    }

    void pickerBleSink(const char* _line)
    {
        picker::ble::sendReply(_line);
    }

    void pickerBleConnection(bool _connected)
    {
        // Locking is fail-closed: every new link starts locked and dropping the link
        // locks it again, so an unlocked session never outlives its connection.
        (void)_connected;
        picker::link::setLocked(picker::link::Source::ble, true);
    }

    void pickerBleLine(const char* _line)
    {
        if (_line == nullptr)
        {
            return;
        }
        picker::link::Command command;
        if (strlen(_line) >= sizeof(command.line))
        {
            picker::ble::sendReply("error line too long");
            return;
        }
        if (!picker::proto::parse(picker::link::Source::ble, _line, command) ||
            command.kind == picker::link::Kind::debug)
        {
            picker::ble::sendReply("error syntax");
            return;
        }
        const picker::link::SubmitResult submitted = picker::link::submit(command);
        if (submitted == picker::link::SubmitResult::full)
        {
            picker::ble::sendReply("error busy queue full");
        }
        else if (submitted == picker::link::SubmitResult::rateLimited)
        {
            picker::ble::sendReply("error busy rate limit");
        }
    }

    void uartTask(void*)
    {
        char line[64];
        size_t length = 0;

        while (true)
        {
            uint8_t byte = 0;
            const int received = uart_read_bytes(UART_NUM_0, &byte, 1, pdMS_TO_TICKS(2));
            if (waveActive && waveReady)
            {
                // Dump one revolution, then let the FOC loop capture the next. The
                // UART is the bottleneck here, not the sampling: 72 lines at 115200
                // takes ~10 ms, which is why this cannot run inside the loop.
                for (int i = 0; i < kWaveFrames; i++)
                {
                    printf("%.1f,%.1f,%.1f\n", waveBufA[i], waveBufB[i], waveBufC[i]);
                }
                waveFill = 0;
                waveReady = false;
            }
            if (received == 1)
            {
                if (byte == '\r' || byte == '\n')
                {
                    if (length > 0)
                    {
                        line[length] = '\0';
                        picker::link::Command command;
                        if (picker::proto::parse(picker::link::Source::uart, line, command))
                        {
                            const picker::link::SubmitResult submitted = picker::link::submit(command);
                            if (submitted == picker::link::SubmitResult::full)
                            {
                                picker::link::respond("error busy queue full");
                            }
                            else if (submitted == picker::link::SubmitResult::rateLimited)
                            {
                                picker::link::respond("error busy rate limit");
                            }
                        }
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

    esp_err_t nvsResult = nvs_flash_init();
    if (nvsResult == ESP_ERR_NVS_NO_FREE_PAGES || nvsResult == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        nvs_flash_erase();
        nvsResult = nvs_flash_init();
    }
    if (nvsResult != ESP_OK)
    {
        ESP_LOGW(kTag, "nvs init failed: %s, gripper config will not persist", esp_err_to_name(nvsResult));
    }

    // The indicator comes up before anything that takes time. initFOC() blocks for
    // several seconds and no other task exists yet, so a strip initialised after it
    // leaves the whole start-up sequence invisible - which is exactly what the
    // operator reads as "the machine did nothing".
    if (!picker::led::begin(static_cast<int>(kPinLedData), kLedCount))
    {
        ESP_LOGW(kTag, "led strip unavailable");
    }
    picker::led::setMode(picker::led::Mode::boot);

    if (encoder.begin() != ESP_OK)
    {
        ESP_LOGE(kTag, "encoder init failed");
        return;
    }
    motor.linkSensor(&encoder);

    driver.voltage_power_supply = kSupplyVoltage;
    // Starts at the calibration rail and is raised to the supply once the offsets
    // are measured - see kCalibrationRail and the current-sense block below.
    driver.voltage_limit = kCalibrationRail;
    // Recorded for the status printout only - the ESP port does not read this member.
    // esp_hal_bldc_3pwm.cpp derives period_ticks from _PWM_FREQUENCY
    // (esp_hal_bldc_3pwm.h:21), so the carrier is 20 kHz and neither this line nor
    // the LEDC path can change it. Setting it to 25000 here was misleading: it
    // looked like a live setting while the hardware ran at 20 kHz all along, which
    // is why every timing figure in this file (50 us period, 43.75 us window at a
    // 3 V rail) has always matched a 20 kHz carrier.
    driver.pwm_frequency = 20000;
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
    // Min-phase clamp instead of centred modulation. It pulls the lowest phase to
    // 0 V rather than adding a DC offset, so at rest all three sit at 0 V and the
    // all-low-side sampling window is the whole carrier period regardless of the
    // rail. Output to the motor is identical; what changes is that the rail can
    // now be the real supply without starving the sampler.
    motor.modulation_centered = 0;
    motor.controller = MotionControlType::velocity;
    motor.torque_controller = TorqueControlType::voltage;

#if ENABLE_CURRENT_LOOP
    currentSense.linkDriver(&driver);
    if (currentSense.init())
    {
        motor.linkCurrentSense(&currentSense);
        motor.torque_controller = TorqueControlType::foc_current;
        // Offsets are measured, so the bridge gets the full rail back. This only
        // works together with the min-phase clamp below: with centred modulation a
        // 12 V rail means 50 % resting duty, and the measured result was a sampler
        // that reads garbage and a d-axis that rails (id swung +/-1 A at rest).
        driver.voltage_limit = kSupplyVoltage;
        ESP_LOGI(kTag, "current sense ready, low-side iq control enabled");
    }
    else
    {
        ESP_LOGW(kTag, "current sense init failed, falling back to voltage mode");
    }
#else
    ESP_LOGW(kTag, "current loop disabled at build time, voltage mode");
#endif

    motor.voltage_limit = kUqLimit;
    motor.current_limit = kCurrentLimit;
    // Library defaults (P=3, I=300) are far too aggressive for this motor: with
    // the low-side sampling delay they form a limit cycle that shakes the shaft
    // while standing still (3.4 deg peak-to-peak). Measured peak-to-peak angle
    // at standstill: 3.0 -> 1.54 deg, 0.5 -> 1.14, 0.2 -> 0.044, 0.1 -> 0.022.
    motor.PID_current_q.P = kCurrentPidP;
    motor.PID_current_q.I = kCurrentPidI;
    motor.PID_current_d.P = kCurrentPidP;
    motor.PID_current_d.I = kCurrentPidI;
    motor.LPF_current_q.Tf = kCurrentLpf;
    motor.LPF_current_d.Tf = kCurrentLpf;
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
    FocRecord storedFoc = {};
    const bool focRestored = loadFocRecord(storedFoc);
    if (focRestored)
    {
        motor.sensor_direction = static_cast<Direction>(storedFoc.direction);
        motor.zero_electric_angle = storedFoc.zeroElectricAngle;
        motor.motor_status = FOCMotorStatus::motor_ready;
        applyCurrentSenseFlags(storedFoc.csFlags);
        currentSenseAligned = true;
        currentSenseFlags = storedFoc.csFlags;
        ESP_LOGI(kTag, "foc zero restored: zero=%.4f rad dir=%d cs=0x%02X",
                 static_cast<double>(motor.zero_electric_angle),
                 static_cast<int>(motor.sensor_direction),
                 static_cast<unsigned>(storedFoc.csFlags));
    }
    else
    {
        motor.sensor_direction = Direction::UNKNOWN;
        motor.zero_electric_angle = NOT_SET;
        motor.motor_status = FOCMotorStatus::motor_uncalibrated;
        currentSenseAligned = false;
        ESP_LOGW(kTag, "no foc zero stored, send !FOC to calibrate");
    }
    encoder.update();
    motor.shaft_angle = motor.shaftAngle();

    picker::led::setMode(picker::led::Mode::check);

    targetValue = 0.0f;

    const picker::gripper::BoardHooks pickerHooks = {
        pickerEnableMotor,
        pickerDisableMotor,
        pickerHoldPosition,
        pickerMoveToAngleRad,
        pickerApplyLimits,
        pickerMotorAngleRad,
        pickerMotorVelocityRadS,
        pickerMotorCurrentA,
        pickerBoardTemperatureC,
        pickerBusVolts,
        pickerDriverFault,
        pickerRunFocCalibration,
    };
    picker::gripper::begin(pickerHooks);
    picker::gripper::setAlignmentReady(focRestored);
    picker::link::registerChannel(picker::link::Source::uart, pickerUartSink);
    picker::link::registerChannel(picker::link::Source::ble, pickerBleSink);
    if (!picker::link::begin(picker::proto::execute, pickerDebugLine))
    {
        ESP_LOGW(kTag, "command queue unavailable");
    }
    picker::proto::begin(pickerRespond);

    // initFOC() leaves the bridge enabled with target 0 in velocity mode. The rack
    // spring back-drives the pinion, the velocity integrator winds up to the current
    // limit and both jaws clamp at that current right after boot. Park the bridge at
    // the configured cap instead; nothing conducts until the gripper starts.
    motor.updateCurrentLimit(picker::gripper::config().maxCurrentA);
    motor.disable();

    const uint8_t dipValue = readDipValue();
    const uint8_t nodeId = static_cast<uint8_t>(dipValue + 1);
    picker::gripper::config().nodeId = nodeId;
    ESP_LOGI(kTag, "dip=%u node id=%u", static_cast<unsigned>(dipValue), static_cast<unsigned>(nodeId));

    if (!picker::imu::begin(kPinI2cSda, kPinI2cScl))
    {
        ESP_LOGW(kTag, "imu unavailable");
    }
    if (!picker::power::begin(kPinNtcAdc, kPinVbusAdc))
    {
        ESP_LOGW(kTag, "ntc pin unusable");
    }
    picker::power::poll();
    vTaskDelay(pdMS_TO_TICKS(20));
    picker::power::poll();

    if (!picker::can::begin(kPinCanTx, kPinCanRx, 1000000, nodeId))
    {
        ESP_LOGW(kTag, "can unavailable: tx=%d rx=%d node=%u",
                 static_cast<int>(kPinCanTx), static_cast<int>(kPinCanRx), static_cast<unsigned>(nodeId));
    }

    // The self-check segment owns 3 x 180 ms on the ring; hold until it has played so
    // the verdict (idle or blocked) never truncates it halfway.
    vTaskDelay(pdMS_TO_TICKS(700));
    if (picker::gripper::start())
    {
        picker::led::setMode(picker::led::Mode::idle);
        ESP_LOGI(kTag, "start-up self-check passed, gripper idle");
    }
    else
    {
        const picker::gripper::BlockReason reason = picker::gripper::blockReason();
        if (reason == picker::gripper::BlockReason::notCalibrated)
        {
            picker::led::setMode(picker::led::Mode::setup);
            ESP_LOGW(kTag, "not commissioned: foc=%d cal=%d, send !FOC or !CAL",
                     picker::gripper::isFocReady() ? 1 : 0,
                     picker::gripper::isCalibrated() ? 1 : 0);
        }
        else
        {
            picker::led::setMode(picker::led::Mode::blocked, ledReason(reason));
            ESP_LOGW(kTag, "start-up self-check blocked: reason=%u", static_cast<unsigned>(reason));
        }
    }

    if (!picker::ble::begin(pickerBleLine))
    {
        ESP_LOGW(kTag, "ble unavailable");
    }
    else
    {
        picker::ble::setConnectionHandler(pickerBleConnection);
    }

    xTaskCreatePinnedToCore(focTask, "foc", 8192, nullptr, 20, &focTaskHandle, 1);
    xTaskCreatePinnedToCore(uartTask, "uart", 4096, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(pickerTask, "picker", 3072, nullptr, 4, nullptr, 0);

    ESP_LOGI(kTag, "ready, type h for commands");
}
