#include <Arduino.h>
#include <SimpleFOC.h>
#include <driver/adc.h>
#include <esp_clk.h>
#include <SPI.h>
#include <driver/mcpwm.h>
#include <esp_intr_alloc.h>
#include <soc/mcpwm_reg.h>
#include <soc/mcpwm_struct.h>
#include <soc/sens_reg.h>
#include <drivers/hardware_specific/esp32/esp32_driver_mcpwm.h>
#include "../hal_board.h"
#include "../hal_config.h"

namespace
{
    class McPwmDriver : public BLDCDriver3PWM
    {
    public:
        McPwmDriver(int pinA, int pinB, int pinC) : BLDCDriver3PWM(pinA, pinB, pinC) {}

        void setPwm(float Ua, float Ub, float Uc) override
        {
            dc_a = _constrain(Ua / voltage_power_supply, 0.0f, 1.0f);
            dc_b = _constrain(Ub / voltage_power_supply, 0.0f, 1.0f);
            dc_c = _constrain(Uc / voltage_power_supply, 0.0f, 1.0f);

            if (!fastWrites)
            {
                BLDCDriver3PWM::setPwm(Ua, Ub, Uc);
                return;
            }

            writeCompare(0, dc_a);
            writeCompare(1, dc_b);
            writeCompare(2, dc_c);
        }

        void armFastWrites(int unit)
        {
            mcpwmUnit = unit;
            genA[0] = MCPWM_GEN0_TSTMP_A_REG(unit);
            genA[1] = MCPWM_GEN1_TSTMP_A_REG(unit);
            genA[2] = MCPWM_GEN2_TSTMP_A_REG(unit);
            genCfg[0] = MCPWM_GEN0_STMP_CFG_REG(unit);
            genCfg[1] = MCPWM_GEN1_STMP_CFG_REG(unit);
            genCfg[2] = MCPWM_GEN2_STMP_CFG_REG(unit);

            for (uint8_t index = 0; index < 3; index++)
            {
                cfgBase[index] = REG_READ(genCfg[index]) & ~MCPWM_GEN0_A_SHDW_FULL;
            }
            fastWrites = true;
        }

        void setCompareFullScale(uint32_t scale) { fullScale = scale; }
        bool compareFullScaleReady() const { return fullScale != 0; }
        uint32_t compareFullScaleValue() const { return fullScale; }
        void disarmFastWrites() { fastWrites = false; }

    private:
        void writeCompare(uint8_t gen, float duty)
        {
            const uint32_t compare = static_cast<uint32_t>(duty * static_cast<float>(fullScale) + 0.5f);
            REG_WRITE(genA[gen], compare & MCPWM_GEN0_A);
            REG_WRITE(genCfg[gen], cfgBase[gen] | MCPWM_GEN0_A_SHDW_FULL);
        }

        bool fastWrites = false;
        int mcpwmUnit = 0;
        uint32_t fullScale = 0;
        uint32_t genA[3] = {0, 0, 0};
        uint32_t genCfg[3] = {0, 0, 0};
        uint32_t cfgBase[3] = {0, 0, 0};
    };

    McPwmDriver pwmDriver(HAL_PIN_MOTOR_PWMA, HAL_PIN_MOTOR_PWMB, HAL_PIN_MOTOR_PWMC);
    BLDCMotor bldcMotor(HAL_MOTOR_POLE_PAIRS);

#if HAL_MOTOR_CURRENT_SENSE
    constexpr uint8_t kPhaseCount = 2;
    constexpr uint16_t kAdcFullScale = 4095;
    constexpr uint16_t kAdcDataMask = 0x0FFFu;
    constexpr uint16_t kAdcTimeout = 0xFFFFu;
    constexpr uint32_t kAdcSpinLimit = 300;
    constexpr uint32_t kPollPerMicro = 64;
    constexpr uint32_t kTepTimeoutUs = 4UL * (1000000UL / HAL_MOTOR_PWM_FREQUENCY) * HAL_FOC_TEP_DIVIDER;
    constexpr uint32_t kTepSpinLimit = kTepTimeoutUs * kPollPerMicro;
    constexpr uint32_t kTimeoutFuse = 8;
    constexpr uint16_t kOffsetSampleCount = 256;
    constexpr float kAdcReferenceMv = 3300.0f;
    constexpr uint32_t kAtten11dB = 3;

    const uint8_t phasePads[kPhaseCount] = {HAL_PIN_MOTOR_SOA, HAL_PIN_MOTOR_SOB};

    uint8_t phaseChannels[kPhaseCount] = {0, 0};
    uint8_t vbusChannel = 0xFF;
    uint8_t tempChannel = 0xFF;
    volatile uint16_t phaseRaw[kPhaseCount] = {0, 0};
    uint16_t phaseHeldRaw[kPhaseCount] = {0, 0};
    volatile uint32_t samplerTimeouts = 0;
    volatile uint32_t isrSamples = 0;
    volatile bool samplerFault = false;
    float phaseOffsetMv[kPhaseCount] = {0.0f, 0.0f};
    mcpwm_dev_t* samplerDev = nullptr;
    bool samplerReady = false;
    uint32_t isrDividerCount = 0;
    uint32_t pollDividerCount = 0;
    int samplerUnitIndex = 0;
    uint32_t syncWaitCount = 0;
    uint32_t rangeRejects = 0;
    uint32_t windowOverruns = 0;
    uint32_t lateStarts = 0;

#if HAL_MOTOR_CURRENT_SENSE
    uint16_t probeRaw[HAL_MOTOR_PROBE_MAX] = {0};
    uint16_t probeGapUs[HAL_MOTOR_PROBE_MAX] = {0};
#endif

    constexpr uint16_t kTraceMax = 1024;
    uint16_t traceStride = 10;

    struct TraceSample
    {
        uint16_t degreeCenti;
        int16_t velocityCenti;
        int16_t currentMilli;
        int16_t commandMilli;
    };

    TraceSample traceBuf[kTraceMax];
    volatile uint16_t traceCount = 0;
    volatile uint16_t traceLimit = 0;
    volatile bool traceActive = false;
    volatile bool traceReady = false;
    uint16_t traceStrideCount = 0;

    bool useSvPwm = HAL_MOTOR_SVPWM != 0;
    uint8_t adcClkDivNow = HAL_MOTOR_CS_SAR_CLK_DIV;

    float voltageLimitNow = HAL_MOTOR_VOLTAGE_LIMIT;
    float currentLimitNow = HAL_MOTOR_CURRENT_LIMIT;

    float torqueVoltageLimit()
    {
        return HAL_MOTOR_TORQUE_VOLTAGE_LIMIT < voltageLimitNow ? HAL_MOTOR_TORQUE_VOLTAGE_LIMIT : voltageLimitNow;
    }

    enum class OuterLoop
    {
        none = 0,
        velocity,
        angle,
    };

    struct LoopState
    {
        float integral = 0.0f;
        float target = 0.0f;
        float measure = 0.0f;
        float output = 0.0f;
    };

    OuterLoop outerLoop = OuterLoop::none;
    LoopState velocityLoop;
    LoopState angleLoop;
    float velocityKp = HAL_MOTOR_VEL_PID_P;
    float velocityKi = HAL_MOTOR_VEL_PID_I;
    float angleKp = HAL_MOTOR_ANGLE_PID_P;
    float frictionFeedforward = HAL_MOTOR_FRICTION_FF_A;
    float velocityIntegralLimit = HAL_MOTOR_VEL_INTEGRAL_LIMIT;
    float stictionKick = HAL_MOTOR_STICTION_KICK_A;
    float angleDeadbandRad = HAL_MOTOR_ANGLE_DEADBAND_DEG * 0.0174532925f;
    float kickScale = 1.0f;

    float clampSymmetric(float value, float limit)
    {
        if (value > limit)
        {
            return limit;
        }
        if (value < -limit)
        {
            return -limit;
        }
        return value;
    }

    void applyModulation()
    {
        bldcMotor.foc_modulation = useSvPwm ? FOCModulationType::SpaceVectorPWM
                                            : FOCModulationType::SinePWM;
    }

    void resetOuterLoops()
    {
        velocityLoop = LoopState();
        angleLoop = LoopState();
    }

    float stepVelocityLoop(float dtSeconds)
    {
        const float error = velocityLoop.target - velocityLoop.measure;
        const float feedforward = fabsf(velocityLoop.target) > 0.05f
                                      ? (velocityLoop.target > 0.0f ? frictionFeedforward : -frictionFeedforward)
                                      : 0.0f;

        float integral = velocityLoop.integral + velocityKi * error * dtSeconds;
        integral = clampSymmetric(integral, velocityIntegralLimit);

        float command = velocityKp * error + integral + feedforward;

        const bool pushingHarder = (command * error) > 0.0f;
        const bool saturated = fabsf(command) >= currentLimitNow;
        if (saturated && pushingHarder)
        {
            integral = velocityLoop.integral;
            command = clampSymmetric(velocityKp * error + integral + feedforward, currentLimitNow);
        }
        velocityLoop.integral = integral;

        const float targetMag = fabsf(velocityLoop.target);
        if (targetMag > HAL_MOTOR_STICTION_SPEED)
        {
            const float deficit = 1.0f - fabsf(velocityLoop.measure) / targetMag;
            const float ramp = (deficit - 0.5f) * 2.5f;
            if (ramp > 0.0f)
            {
                const float bounded = ramp > 1.0f ? 1.0f : ramp;
                const float assist = stictionKick * bounded * kickScale;
                if (fabsf(command) < assist)
                {
                    command = velocityLoop.target > 0.0f ? assist : -assist;
                }
            }
        }

        velocityLoop.output = clampSymmetric(command, currentLimitNow);
        return velocityLoop.output;
    }

    uint8_t velocityWindow = 3;
    bool usePllVelocity = false;
    float velocityFeedbackTf = HAL_MOTOR_VEL_LPF_TF;
    float velocityFeedbackFiltered = 0.0f;
    constexpr float kDegToRad = 0.01745329251f;

    constexpr uint8_t kVelocityWindowMax = 32;
    float velocityAngleHist[kVelocityWindowMax];
    uint32_t velocityTimeHist[kVelocityWindowMax];
    uint8_t velocityIndex = 0;
    bool velocityPrimed = false;
    float unwrappedAngle = 0.0f;
    float lastRawAngle = 0.0f;
    float measuredVelocity = 0.0f;

    void primeVelocityEstimator()
    {
        const float raw = HAL::GetEncoderData().angleDeg * kDegToRad;
        lastRawAngle = raw;
        unwrappedAngle = raw;
        const uint32_t nowUs = micros();
        for (uint8_t index = 0; index < kVelocityWindowMax; index++)
        {
            velocityAngleHist[index] = raw;
            velocityTimeHist[index] = nowUs;
        }
        velocityIndex = 0;
        velocityPrimed = true;
        measuredVelocity = 0.0f;
    }

    void updateVelocityEstimate()
    {
        if (!velocityPrimed)
        {
            primeVelocityEstimator();
            return;
        }

        const float raw = HAL::GetEncoderData().angleDeg * kDegToRad;
        float delta = raw - lastRawAngle;
        if (delta > 3.14159265f)
        {
            delta -= 6.28318531f;
        }
        else if (delta < -3.14159265f)
        {
            delta += 6.28318531f;
        }
        lastRawAngle = raw;
        unwrappedAngle += delta;

        const uint32_t nowUs = micros();
        velocityAngleHist[velocityIndex] = unwrappedAngle;
        velocityTimeHist[velocityIndex] = nowUs;
        velocityIndex = static_cast<uint8_t>((velocityIndex + 1u) % velocityWindow);

        const uint32_t elapsedUs = nowUs - velocityTimeHist[velocityIndex];
        if (elapsedUs >= 2000u)
        {
            measuredVelocity = (unwrappedAngle - velocityAngleHist[velocityIndex]) * 1000000.0f / static_cast<float>(elapsedUs);
        }
    }

    float stepOuterLoop(float dtSeconds)
    {
        float raw = usePllVelocity ? bldcMotor.shaft_velocity : measuredVelocity;
        if (velocityFeedbackTf > 0.0f)
        {
            const float alpha = velocityFeedbackTf / (velocityFeedbackTf + dtSeconds);
            velocityFeedbackFiltered = alpha * velocityFeedbackFiltered + (1.0f - alpha) * raw;
            raw = velocityFeedbackFiltered;
        }
        velocityLoop.measure = raw;

        if (outerLoop == OuterLoop::angle)
        {
            const float error = angleLoop.target - unwrappedAngle;
            const float magnitude = fabsf(error);
            HAL::GetMotorData().angleTargetRad = angleLoop.target;
            HAL::GetMotorData().angleActualRad = unwrappedAngle;
            HAL::GetMotorData().angleErrRad = error;

            if (magnitude <= angleDeadbandRad)
            {
                angleLoop.output = 0.0f;
                velocityLoop.target = 0.0f;
                velocityLoop.integral = 0.0f;
                kickScale = 0.0f;
                return 0.0f;
            }

            {
                const float beyond = magnitude - angleDeadbandRad;
                const float profile = sqrtf(2.0f * HAL_MOTOR_ANGLE_DECEL * magnitude);
                const float limited = profile < angleKp * magnitude ? profile : angleKp * magnitude;
                const float capped = limited < HAL_MOTOR_ANGLE_PID_LIMIT ? limited : HAL_MOTOR_ANGLE_PID_LIMIT;
                angleLoop.output = error >= 0.0f ? capped : -capped;
                velocityLoop.target = angleLoop.output;

                const float window = angleDeadbandRad * 4.0f;
                kickScale = beyond < window ? beyond / window : 1.0f;
            }
        }

        return stepVelocityLoop(dtSeconds);
    }

    uint32_t sampleDelayUs = HAL_MOTOR_CS_SAMPLE_DELAY_US;
    volatile uint32_t valleyMarkUs = 0;
    bool sarDirect = false;

    constexpr float kCarrierPeriodUs = 1000000.0f / static_cast<float>(HAL_MOTOR_PWM_FREQUENCY);

    float phaseMaxDuty()
    {
        float maxDuty = pwmDriver.dc_a;
        if (pwmDriver.dc_b > maxDuty)
        {
            maxDuty = pwmDriver.dc_b;
        }
        if (pwmDriver.dc_c > maxDuty)
        {
            maxDuty = pwmDriver.dc_c;
        }
        return maxDuty < 0.0f ? 0.0f : (maxDuty > 1.0f ? 1.0f : maxDuty);
    }

    float lowSideWindowUs(float maxDuty)
    {
        return (1.0f - maxDuty) * kCarrierPeriodUs;
    }

    float autoSampleOffsetUs(float maxDuty)
    {
        const float offset = maxDuty * kCarrierPeriodUs * 0.5f + HAL_MOTOR_CS_BLANKING_US;
        const float limit = kCarrierPeriodUs - 1.0f;
        return offset > limit ? limit : offset;
    }

    void sarBeginRtc()
    {
        CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_MUX_REG, SENS_SAR1_DIG_FORCE);
        SET_PERI_REG_MASK(SENS_SAR_POWER_XPD_SAR_REG, SENS_SARCLK_EN);
        REG_SET_FIELD(SENS_SAR_POWER_XPD_SAR_REG, SENS_FORCE_XPD_SAR, 2);
        REG_SET_FIELD(SENS_SAR_READER1_CTRL_REG, SENS_SAR1_CLK_DIV, adcClkDivNow);
    }

    void sarEnsureRtc()
    {
        if (REG_READ(SENS_SAR_MEAS1_MUX_REG) & SENS_SAR1_DIG_FORCE)
        {
            CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_MUX_REG, SENS_SAR1_DIG_FORCE);
            SET_PERI_REG_MASK(SENS_SAR_POWER_XPD_SAR_REG, SENS_SARCLK_EN);
            REG_SET_FIELD(SENS_SAR_POWER_XPD_SAR_REG, SENS_FORCE_XPD_SAR, 2);
        }
    }

    uint16_t sarConvert(uint8_t channel)
    {
        SET_PERI_REG_BITS(SENS_SAR_MEAS1_CTRL2_REG, SENS_SAR1_EN_PAD, 1u << channel, SENS_SAR1_EN_PAD_S);
        SET_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_FORCE | SENS_MEAS1_START_SAR);

        uint32_t spins = 0;
        while ((REG_READ(SENS_SAR_MEAS1_CTRL2_REG) & SENS_MEAS1_DONE_SAR) == 0 && spins < kAdcSpinLimit)
        {
            spins++;
        }

        const uint16_t value = static_cast<uint16_t>(REG_READ(SENS_SAR_MEAS1_CTRL2_REG) & SENS_MEAS1_DATA_SAR);
        CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_SAR);
        if (spins >= kAdcSpinLimit)
        {
            return kAdcTimeout;
        }
        return value;
    }

    uint16_t readAdcChannel(uint8_t channel)
    {
        if (sarDirect)
        {
            sarEnsureRtc();
            const uint16_t raw = sarConvert(channel);
            if (raw == kAdcTimeout || raw > kAdcFullScale)
            {
                return kAdcTimeout;
            }
            return raw;
        }

        const int raw = adc1_get_raw(static_cast<adc1_channel_t>(channel));
        if (raw < 0 || raw > kAdcFullScale)
        {
            return kAdcTimeout;
        }
        return static_cast<uint16_t>(raw);
    }

    uint16_t readChannelRaw(uint8_t index)
    {
        return readAdcChannel(phaseChannels[index]);
    }

    void samplerHoldPrevious()
    {
        for (uint8_t index = 0; index < kPhaseCount; index++)
        {
            phaseRaw[index] = phaseHeldRaw[index];
        }
    }

    void samplerPollAndRead()
    {
        if (!samplerReady || samplerFault)
        {
            return;
        }

        for (uint8_t index = 0; index < kPhaseCount; index++)
        {
            const uint16_t raw = readChannelRaw(index);
            if (raw == kAdcTimeout)
            {
                samplerTimeouts++;
                continue;
            }

            if (raw < HAL_MOTOR_CS_RAW_FLOOR || raw > HAL_MOTOR_CS_RAW_CEILING)
            {
                rangeRejects++;
                continue;
            }

            phaseRaw[index] = raw;
            phaseHeldRaw[index] = raw;
        }
    }

#if HAL_FOC_SYNC_ISR && !HAL_FOC_TEP_POLL
    void IRAM_ATTR samplerIsr(void*)
    {
        if (samplerDev == nullptr)
        {
            return;
        }
        if (samplerDev->int_st.timer0_tep_int_st == 0)
        {
            return;
        }
        samplerDev->int_clr.timer0_tep_int_clr = 1;
        isrSamples++;

        if (++isrDividerCount < HAL_FOC_TEP_DIVIDER)
        {
            return;
        }
        isrDividerCount = 0;
        gFocIsrFrames++;
    }
#endif

    float phaseMillivolts(uint8_t index)
    {
        return static_cast<float>(phaseRaw[index]) * kAdcReferenceMv / kAdcFullScale;
    }

    class PhaseCurrentSampler : public CurrentSense
    {
    public:
        int init() override
        {
            initialized = true;
            return 1;
        }

        int driverAlign(float) override
        {
            return 1;
        }

        PhaseCurrent_s getPhaseCurrents() override
        {
            PhaseCurrent_s currents;
            currents.a = phaseAmps(0);
            currents.b = phaseAmps(1);
            currents.c = -(currents.a + currents.b);
            return currents;
        }

        static float phaseAmps(uint8_t index)
        {
            return (phaseOffsetMv[index] - phaseMillivolts(index)) / HAL_MOTOR_CS_MV_PER_AMP;
        }
    };

    PhaseCurrentSampler phaseCurrentSampler;

    bool samplerBegin()
    {
        adc1_config_width(ADC_WIDTH_BIT_12);
        adc_set_clk_div(1);

        for (uint8_t index = 0; index < kPhaseCount; index++)
        {
            const int channel = digitalPinToAnalogChannel(phasePads[index]);
            if (channel < 0 || channel > 9)
            {
                return false;
            }
            phaseChannels[index] = static_cast<uint8_t>(channel);
            pinMode(phasePads[index], ANALOG);
            adc1_config_channel_atten(static_cast<adc1_channel_t>(channel), ADC_ATTEN_DB_11);
        }

        const int vbus = digitalPinToAnalogChannel(HAL_PIN_VBUS_ADC);
        const int temp = digitalPinToAnalogChannel(HAL_PIN_TEMP_ADC);
        if (vbus >= 0 && vbus <= 9)
        {
            vbusChannel = static_cast<uint8_t>(vbus);
            pinMode(HAL_PIN_VBUS_ADC, ANALOG);
            adc1_config_channel_atten(static_cast<adc1_channel_t>(vbus), ADC_ATTEN_DB_11);
        }
        if (temp >= 0 && temp <= 9)
        {
            tempChannel = static_cast<uint8_t>(temp);
            pinMode(HAL_PIN_TEMP_ADC, ANALOG);
            adc1_config_channel_atten(static_cast<adc1_channel_t>(temp), ADC_ATTEN_DB_11);
        }

        SET_PERI_REG_MASK(SENS_SAR_MEAS1_MUX_REG, SENS_SAR1_DIG_FORCE);
        sarBeginRtc();
        sarDirect = HAL_MOTOR_CS_SAR_DIRECT != 0;
        return true;
    }

    void samplerReadPower()
    {
        if (!samplerReady || vbusChannel == 0xFF || tempChannel == 0xFF)
        {
            return;
        }

        const uint16_t vinRaw = readAdcChannel(vbusChannel);
        const uint16_t tempRaw = readAdcChannel(tempChannel);
        HAL::PowerAdoptRaw(vinRaw, tempRaw);
    }


    void samplerValidatePaths()
    {
        for (uint8_t index = 0; index < kPhaseCount; index++)
        {
            const int digital = adc1_get_raw(static_cast<adc1_channel_t>(phaseChannels[index]));
            const uint16_t rtc = sarConvert(phaseChannels[index]);
            Serial.printf("motor: adc ch%u digital %d rtc %u use %s\n",
                   phaseChannels[index],
                   digital,
                   rtc,
                   sarDirect ? "rtc" : "digital");
        }
    }

    void samplerCalibrateOffsets()
    {
        for (uint8_t index = 0; index < kPhaseCount; index++)
        {
            uint32_t sum = 0;
            uint16_t count = 0;
            for (uint16_t n = 0; n < kOffsetSampleCount; n++)
            {
                const uint16_t raw = readChannelRaw(index);
                if (raw != kAdcTimeout)
                {
                    sum += raw;
                    count++;
                }
            }
            if (count == 0)
            {
                continue;
            }
            const uint16_t mean = static_cast<uint16_t>(sum / count);
            phaseRaw[index] = mean;
            phaseOffsetMv[index] = static_cast<float>(mean) * kAdcReferenceMv / kAdcFullScale;
        }
    }

    void samplerStart()
    {
        ESP32MCPWMDriverParams* driverParams = static_cast<ESP32MCPWMDriverParams*>(pwmDriver.params);
        samplerDev = driverParams->mcpwm_dev;
        samplerUnitIndex = static_cast<int>(driverParams->mcpwm_unit);
        samplerDev->int_ena.timer0_tep_int_ena = 0;
        samplerDev->int_clr.timer0_tep_int_clr = 1;

        const float halfSupply = HAL_MOTOR_VOLTAGE_SUPPLY * 0.5f;
        pwmDriver.setPwm(halfSupply, halfSupply, halfSupply);
        const uint32_t compareAtHalf = REG_READ(MCPWM_GEN0_TSTMP_A_REG(samplerUnitIndex));
        const uint32_t timerPeriod = samplerDev->timer[0].timer_cfg0.timer_period;
        Serial.printf("motor: pwm compare %lu at duty 0.50, timer period %lu\n",
                      static_cast<unsigned long>(compareAtHalf),
                      static_cast<unsigned long>(timerPeriod));

#if HAL_FOC_SYNC_ISR && !HAL_FOC_TEP_POLL
        const esp_err_t isrResult = mcpwm_isr_register(driverParams->mcpwm_unit,
                                                       samplerIsr,
                                                       nullptr,
                                                       ESP_INTR_FLAG_LEVEL1 | ESP_INTR_FLAG_SHARED,
                                                       nullptr);
        if (isrResult == ESP_OK)
        {
            samplerDev->int_ena.timer0_tep_int_ena = 1;
            Serial.printf("motor: tep isr ok, hw sync %dHz\n", HAL_MOTOR_PWM_FREQUENCY / HAL_FOC_TEP_DIVIDER);
        }
        else
        {
            Serial.printf("motor: tep isr %d, using counter-aligned pacing at %dHz\n",
                   static_cast<int>(isrResult),
                   HAL_MOTOR_PWM_FREQUENCY / HAL_FOC_TEP_DIVIDER);
        }
#else
        Serial.printf("motor: valley poll sync %dHz, tep isr off\n", HAL_MOTOR_PWM_FREQUENCY / HAL_FOC_TEP_DIVIDER);
#endif
        samplerReady = true;
    }

#if HAL_MOTOR_CS_SELFTEST
    void samplerSelfTest()
    {
        static const float testVolts[] = {0.10f, 0.20f, 0.30f, 0.50f, 0.80f};
        const float expectedPerVolt = 1.0f / HAL_MOTOR_PHASE_RESISTANCE;

        Serial.printf("cs selftest: d-axis only, expect id=Uq/Rs=%.3f A/V (Rs=%.2f)\n",
               expectedPerVolt,
               HAL_MOTOR_PHASE_RESISTANCE);

        for (uint8_t step = 0; step < sizeof(testVolts) / sizeof(testVolts[0]); step++)
        {
            const float volts = testVolts[step];
            bldcMotor.setPhaseVoltage(0.0f, volts, bldcMotor.electricalAngle());
            delay(HAL_MOTOR_CS_SELFTEST_SETTLE_MS);

            float sumA = 0.0f;
            float sumB = 0.0f;
            float sumQ = 0.0f;
            float sumD = 0.0f;
            for (uint16_t n = 0; n < HAL_MOTOR_CS_SELFTEST_SAMPLES; n++)
            {
                sumA += PhaseCurrentSampler::phaseAmps(0);
                sumB += PhaseCurrentSampler::phaseAmps(1);
                const DQCurrent_s dq = phaseCurrentSampler.getFOCCurrents(bldcMotor.electricalAngle());
                sumQ += dq.q;
                sumD += dq.d;
                delay(2);
            }

            const float invCount = 1.0f / static_cast<float>(HAL_MOTOR_CS_SELFTEST_SAMPLES);
            const float ampsA = sumA * invCount;
            const float ampsB = sumB * invCount;
            const float ampsQ = sumQ * invCount;
            const float ampsD = sumD * invCount;
            const float ampsC = -(ampsA + ampsB);
            const float expected = volts * expectedPerVolt;

            Serial.printf("cs selftest: ud=%.2fV id=%+.3f iq=%+.3f | A=%+.3f B=%+.3f C=%+.3f | expect %.3f A | err %+.0f%%\n",
                   volts,
                   ampsD,
                   ampsQ,
                   ampsA,
                   ampsB,
                   ampsC,
                   expected,
                   expected != 0.0f ? (ampsD - expected) / expected * 100.0f : 0.0f);
            Serial.printf("cs selftest:   raw %u/%u (offset %.0f/%.0f mV) to=%lu angle=%.2f\n",
                   phaseRaw[0],
                   phaseRaw[1],
                   phaseOffsetMv[0],
                   phaseOffsetMv[1],
                   (unsigned long)samplerTimeouts,
                   bldcMotor.electricalAngle());
        }

        bldcMotor.setPhaseVoltage(0.0f, 0.0f, bldcMotor.electricalAngle());
        delay(20);
        Serial.printf("cs selftest: done\n");
    }
#endif
#endif

    bool initialized = false;
    MOTOR::Mode activeMode = MOTOR::Mode::velocityOpenLoop;
    bool torqueCurrentEnabled = false;

    bool rampComplete = false;
    uint32_t rampStartMs = 0;

    bool holdUdActive = false;
    float holdUdValue = 0.0f;
    bool holdUqActive = false;
    float holdUqValue = 0.0f;

    uint32_t lastCycleUs = 0;
    uint32_t cycleMaxUs = 0;
    uint32_t focCycleCount = 0;
    uint32_t focWindowMs = 0;
    uint32_t outerDividerCount = 0;

#if HAL_MOTOR_STALL_TEST
    uint32_t stallTestStartMs = 0;
    bool stallActive = false;
#endif

    float velocitySum = 0.0f;
    uint16_t velocityCount = 0;
    float velocityMin = 0.0f;
    float velocityMax = 0.0f;
    uint32_t velocityWindowStartMs = 0;

    float currentQSum = 0.0f;
    float currentQMin = 0.0f;
    float currentQMax = 0.0f;
    float voltageQSum = 0.0f;
    float voltageQMin = 0.0f;
    float voltageQMax = 0.0f;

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
            case MOTOR::Mode::torqueCurrent:
                return "torque_current";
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
    Serial.printf("motor: scaffolding only, HAL_MOTOR_ENABLE=0, driver stays asleep\n");
    Serial.printf("motor: planned %d pole pairs, %.1fV supply, %dHz pwm, phases %d/%d/%d\n",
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
        Serial.printf("motor: driver init failed\n");
        return false;
    }

    bldcMotor.linkDriver(&pwmDriver);
    bldcMotor.voltage_limit = voltageLimitNow;
    bldcMotor.velocity_limit = HAL_MOTOR_VELOCITY_LIMIT;
    bldcMotor.phase_resistance = HAL_MOTOR_PHASE_RESISTANCE;
    bldcMotor.KV_rating = HAL_MOTOR_KV;
    bldcMotor.current_limit = HAL_MOTOR_CURRENT_RATED;
    bldcMotor.voltage_sensor_align = HAL_MOTOR_ALIGN_VOLTAGE;
    bldcMotor.controller = toSimpleFocMode(activeMode);

    Sensor* sensor = HAL::EncoderSensorPtr();
    if (sensor == nullptr)
    {
        Serial.printf("motor: encoder not ready, staying open loop\n");
    }
    else
    {
        bldcMotor.linkSensor(sensor);
        bldcMotor.PID_velocity.P = HAL_MOTOR_VEL_PID_P;
        bldcMotor.PID_velocity.I = HAL_MOTOR_VEL_PID_I;
        bldcMotor.PID_velocity.output_ramp = HAL_MOTOR_VEL_PID_RAMP;
        bldcMotor.PID_velocity.limit = HAL_MOTOR_PID_LIMIT;
        bldcMotor.LPF_velocity.Tf = HAL_MOTOR_VEL_LPF_TF;
        bldcMotor.P_angle.P = HAL_MOTOR_ANGLE_PID_P;
        bldcMotor.P_angle.limit = HAL_MOTOR_ANGLE_PID_LIMIT;
        bldcMotor.LPF_angle.Tf = HAL_MOTOR_ANGLE_LPF_TF;
        Serial.printf("motor: sensor linked, vel PID P=%.3f I=%.2f ramp=%.0f limit=%.2fV lpf=%.3f\n",
               HAL_MOTOR_VEL_PID_P,
               HAL_MOTOR_VEL_PID_I,
               HAL_MOTOR_VEL_PID_RAMP,
               HAL_MOTOR_VOLTAGE_LIMIT,
               HAL_MOTOR_VEL_LPF_TF);
    }

#if HAL_MOTOR_CURRENT_SENSE
    if (samplerBegin())
    {
        samplerValidatePaths();
        samplerCalibrateOffsets();
        samplerStart();
        phaseCurrentSampler.init();
        bldcMotor.linkCurrentSense(&phaseCurrentSampler);
        bldcMotor.current_limit = HAL_MOTOR_CURRENT_LIMIT;
        motor.currentSenseReady = true;
        Serial.printf("motor: sampler ready %.1f mV/A | offset %.0f/%.0f mV | ch %u/%u | carrier %dHz\n",
               HAL_MOTOR_CS_MV_PER_AMP,
               phaseOffsetMv[0],
               phaseOffsetMv[1],
               phaseChannels[0],
               phaseChannels[1],
               HAL_MOTOR_PWM_FREQUENCY);
        Serial.printf("motor: low-side window %.1fus at duty 0.5, sampling from valley + duty*T/2 + %.1fus\n",
               lowSideWindowUs(0.5f),
               HAL_MOTOR_CS_BLANKING_US);

        if (phaseOffsetMv[0] < 100.0f || phaseOffsetMv[1] < 100.0f)
        {
            Serial.printf("motor: ADC DEAD, offset near zero - raw probe %u/%u, to=%lu\n",
                   phaseRaw[0],
                   phaseRaw[1],
                   (unsigned long)samplerTimeouts);
        }
    }
    else
    {
        Serial.printf("motor: sampler attach failed, current mode unavailable\n");
    }
#endif

    bldcMotor.init();
    applyModulation();
    motorCalibrateFastPwm();
    motorSetFastPwm(HAL_MOTOR_FAST_PWM != 0);

    initialized = true;
    motor.installed = true;
    bldcMotor.target = HAL_MOTOR_CONTROL_TARGET;
    motor.target = HAL_MOTOR_CONTROL_TARGET;

#if HAL_MOTOR_CURRENT_SENSE && HAL_MOTOR_CURRENT_CLOSED_LOOP
    motorSetTorqueCurrent(true);
#endif

    Serial.printf("motor ready: %s, %d pole pairs, Rs %.2f ohm, KV %.0f, Ilim %.2fA, Ulim %.1fV\n",
           modeName(activeMode),
           HAL_MOTOR_POLE_PAIRS,
           HAL_MOTOR_PHASE_RESISTANCE,
           HAL_MOTOR_KV,
           HAL_MOTOR_CURRENT_RATED,
           HAL_MOTOR_VOLTAGE_LIMIT);
    return true;
#endif
}

void HAL_Board::motorSetFastPwm(bool enabled)
{
    if (enabled && pwmDriver.compareFullScaleReady())
    {
        pwmDriver.armFastWrites(samplerUnitIndex);
        Serial.printf("pwm: fast register writes ON (scale %lu)\n",
                      static_cast<unsigned long>(pwmDriver.compareFullScaleValue()));
        return;
    }

    pwmDriver.disarmFastWrites();
    Serial.printf("pwm: fast register writes %s\n", enabled ? "unavailable" : "OFF");
}

void HAL_Board::motorCalibrateFastPwm()
{
    if (samplerDev == nullptr)
    {
        return;
    }

    HAL::FocTaskPause();
    setDriverSleep(false);
    delay(2);

    const float half = HAL_MOTOR_VOLTAGE_SUPPLY * 0.5f;
    pwmDriver.setPwm(half, half, half);
    delayMicroseconds(50);
    const uint32_t compareAtHalf = REG_READ(MCPWM_GEN0_TSTMP_A_REG(samplerUnitIndex)) & MCPWM_GEN0_A;
    const uint32_t compareB = REG_READ(MCPWM_GEN1_TSTMP_A_REG(samplerUnitIndex)) & MCPWM_GEN0_A;
    const uint32_t compareC = REG_READ(MCPWM_GEN2_TSTMP_A_REG(samplerUnitIndex)) & MCPWM_GEN0_A;

    if (compareAtHalf == 0 || compareAtHalf != compareB || compareAtHalf != compareC)
    {
        Serial.printf("pwm: fast path disabled, 50%% probe uneven (%lu/%lu/%lu)\n",
                      static_cast<unsigned long>(compareAtHalf),
                      static_cast<unsigned long>(compareB),
                      static_cast<unsigned long>(compareC));
        HAL::FocTaskResume();
        return;
    }

    pwmDriver.setCompareFullScale(compareAtHalf * 2u);
    Serial.printf("pwm: compare full scale %lu at duty 0.50 (%lu)\n",
                  static_cast<unsigned long>(compareAtHalf * 2u),
                  static_cast<unsigned long>(compareAtHalf));
    HAL::FocTaskResume();
}

void HAL_Board::motorEnable()
{
    if (!initialized)
    {
        Serial.printf("motor: not initialized, enable ignored\n");
        return;
    }

    setDriverSleep(false);
    delay(HAL_MOTOR_SLEEP_WAKE_DELAY_MS);

    HAL::FocTaskPause();
    bldcMotor.enable();

#if HAL_MOTOR_CURRENT_SENSE
    if (motor.currentSenseReady)
    {
        delay(5);
        const float beforeA = phaseOffsetMv[0];
        const float beforeB = phaseOffsetMv[1];
        samplerCalibrateOffsets();
        Serial.printf("motor: offsets %.0f/%.0f -> %.0f/%.0f mV (driver awake)\n",
               beforeA,
               beforeB,
               phaseOffsetMv[0],
               phaseOffsetMv[1]);
    }
#endif

#if HAL_MOTOR_CLOSED_LOOP
    if (bldcMotor.sensor != nullptr)
    {
        Serial.printf("motor: aligning sensor at %.1fV, %d pole pairs\n",
               HAL_MOTOR_ALIGN_VOLTAGE,
               HAL_MOTOR_POLE_PAIRS);

        const float runLimit = bldcMotor.voltage_limit;
        bldcMotor.voltage_limit = HAL_MOTOR_ALIGN_VOLTAGE;
        bldcMotor.voltage_sensor_align = HAL_MOTOR_ALIGN_VOLTAGE;

        const int alignResult = bldcMotor.initFOC();

        bldcMotor.voltage_limit = runLimit;
        motor.focReady = alignResult != 0;

        Serial.printf("motor: initFOC -> %d (%s), zero_elec=%.3f rad, dir=%d\n",
               alignResult,
               motor.focReady ? "ok" : "failed",
               bldcMotor.zero_electric_angle,
               static_cast<int>(bldcMotor.sensor_direction));
        if (!motor.focReady)
        {
            Serial.printf("motor: alignment failed, staying disabled\n");
            bldcMotor.disable();
            setDriverSleep(true);
            HAL::FocTaskResume();
            return;
        }
        Serial.printf("motor: run voltage limit %.2fV\n", runLimit);
    }
#endif

#if HAL_MOTOR_CURRENT_SENSE && HAL_MOTOR_CS_SELFTEST
    if (motor.currentSenseReady)
    {
        samplerSelfTest();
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
    windowOverruns = 0;
    lateStarts = 0;
    rangeRejects = 0;
    samplerTimeouts = 0;
    motor.sampleMaxUs = 0;

    motor.enabled = true;
    HAL::FocTaskResume();
    Serial.printf("motor: enabled, ramping to %.2f rad/s over %.1fs\n",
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
    Serial.printf("motor: disabled, driver asleep\n");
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

    focCycleCount++;
    const uint32_t focNowMs = millis();
    if (focNowMs - focWindowMs >= 1000u)
    {
        motor.focHz = (focWindowMs == 0) ? 0.0f
                                         : focCycleCount * 1000.0f / static_cast<float>(focNowMs - focWindowMs);
        focCycleCount = 0;
        focWindowMs = focNowMs;
    }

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
        Serial.printf("stall test: %s at %lums\n", shouldStall ? "STALL" : "RELEASE", (unsigned long)elapsedMs);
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

    const uint32_t focStartUs = micros();
    bldcMotor.loopFOC();
    ++outerDividerCount;
    if (outerDividerCount >= HAL_FOC_OUTER_DIVIDER)
    {
        outerDividerCount = 0;
        updateVelocityEstimate();
        bldcMotor.move();
        if (outerLoop != OuterLoop::none)
        {
            const float dtSeconds = static_cast<float>(HAL_FOC_OUTER_DIVIDER) / static_cast<float>(HAL_MOTOR_PWM_FREQUENCY);
            bldcMotor.target = stepOuterLoop(dtSeconds);
            motor.outerCmd = velocityLoop.output;
            motor.outerTarget = velocityLoop.target;
            motor.outerMeasure = velocityLoop.measure;
        }
        motor.outerUs = micros() - focStartUs;
    }
    motor.focUs = micros() - focStartUs;
    if (motor.focUs > motor.focMaxUs)
    {
        motor.focMaxUs = motor.focUs;
    }

    if (holdUdActive || holdUqActive)
    {
        const float holdD = holdUdActive ? holdUdValue : 0.0f;
        const float holdQ = holdUqActive ? holdUqValue : 0.0f;
        bldcMotor.voltage.d = holdD;
        bldcMotor.voltage.q = holdQ;
        bldcMotor.setPhaseVoltage(holdQ, holdD, bldcMotor.electricalAngle());
    }
    motor.voltageQ = bldcMotor.voltage.q;
    motor.voltageD = bldcMotor.voltage.d;
    motor.velocity = bldcMotor.shaft_velocity;
    motor.target = bldcMotor.target;
    motor.controlMode = static_cast<uint8_t>(bldcMotor.controller);
    motor.torqueMode = static_cast<uint8_t>(bldcMotor.torque_controller);
    motor.voltageBemf = bldcMotor.voltage_bemf;
    motor.voltageLimitNow = bldcMotor.voltage_limit;

#if HAL_MOTOR_CURRENT_SENSE
    if (motor.currentSenseReady)
    {
        motor.currentA = PhaseCurrentSampler::phaseAmps(0);
        motor.currentB = PhaseCurrentSampler::phaseAmps(1);
        motor.currentC = -(motor.currentA + motor.currentB);
        const DQCurrent_s dq = phaseCurrentSampler.getFOCCurrents(bldcMotor.electricalAngle());
        motor.currentQ = dq.q;
        motor.currentD = dq.d;
        motor.sampleRawA = phaseRaw[0];
        motor.sampleRawB = phaseRaw[1];
        motor.sampleRawC = 0;
        motor.sampleTimeouts = samplerTimeouts;
    }
#endif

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

    currentQSum += motor.currentQ;
    voltageQSum += motor.voltageQ;
    if (velocityCount == 1 || motor.currentQ < currentQMin)
    {
        currentQMin = motor.currentQ;
    }
    if (velocityCount == 1 || motor.currentQ > currentQMax)
    {
        currentQMax = motor.currentQ;
    }
    if (velocityCount == 1 || motor.voltageQ < voltageQMin)
    {
        voltageQMin = motor.voltageQ;
    }
    if (velocityCount == 1 || motor.voltageQ > voltageQMax)
    {
        voltageQMax = motor.voltageQ;
    }

    const uint32_t nowMs = millis();
    if (nowMs - velocityWindowStartMs >= 1000u)
    {
        const float invCount = velocityCount > 0 ? 1.0f / static_cast<float>(velocityCount) : 0.0f;
        motor.windowAvg = velocitySum * invCount;
        motor.windowMin = velocityMin;
        motor.windowMax = velocityMax;
        motor.windowSamples = velocityCount;
        motor.currentAvg = currentQSum * invCount;
        motor.currentMin = currentQMin;
        motor.currentMax = currentQMax;
        motor.voltageAvg = voltageQSum * invCount;
        motor.voltageMin = voltageQMin;
        motor.voltageMax = voltageQMax;
        velocitySum = 0.0f;
        currentQSum = 0.0f;
        voltageQSum = 0.0f;
        velocityCount = 0;
        velocityWindowStartMs = nowMs;
    }

    static uint32_t rateCount = 0;
    static uint32_t rateWindowMs = 0;
    ++rateCount;
    if (nowMs - rateWindowMs >= 1000u)
    {
        HAL::GetMotorData().focRateHz = rateCount;
        rateCount = 0;
        rateWindowMs = nowMs;
    }

    if (traceActive)
    {
        if (++traceStrideCount >= traceStride)
        {
            traceStrideCount = 0;
            const uint16_t slot = traceCount;
            if (slot < kTraceMax)
            {
                traceBuf[slot].degreeCenti = static_cast<uint16_t>(HAL::GetEncoderData().angleDeg * 100.0f);
                traceBuf[slot].velocityCenti = static_cast<int16_t>(velocityLoop.measure * 100.0f);
                traceBuf[slot].currentMilli = static_cast<int16_t>(motor.currentQ * 1000.0f);
                traceBuf[slot].commandMilli = static_cast<int16_t>(bldcMotor.current_sp * 1000.0f);
                traceCount = slot + 1;
            }
            if (traceCount >= traceLimit)
            {
                traceActive = false;
                traceReady = true;
            }
        }
    }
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
    bldcMotor.voltage_limit = mode == MOTOR::Mode::torqueVoltage ? torqueVoltageLimit()
                                                                 : voltageLimitNow;
    Serial.printf("motor: mode -> %s\n", modeName(mode));
}

void HAL_Board::motorSetTarget(float target)
{
    motor.target = target;
    if (initialized)
    {
        HAL::FocTaskPause();
        bldcMotor.voltage_limit = voltageLimitNow;
        activeMode = MOTOR::Mode::velocity;
        motor.mode = activeMode;
        holdUdActive = false;
        holdUqActive = false;
        rampComplete = true;

        if (torqueCurrentEnabled)
        {
            bldcMotor.controller = MotionControlType::torque;
            bldcMotor.torque_controller = TorqueControlType::foc_current;
            velocityLoop.target = target;
            velocityLoop.integral = 0.0f;
            outerLoop = OuterLoop::velocity;
        }
        else
        {
            bldcMotor.controller = MotionControlType::velocity;
            outerLoop = OuterLoop::none;
            bldcMotor.target = target;
        }
        HAL::FocTaskResume();
    }
}

void HAL_Board::motorHoldVoltage(float voltage)
{
    HAL::FocTaskPause();
    holdUdActive = false;
    holdUqValue = voltage;
    holdUqActive = voltage != 0.0f;
    bldcMotor.voltage_limit = torqueVoltageLimit();
    bldcMotor.controller = MotionControlType::torque;
    bldcMotor.target = 0.0f;
    motor.target = 0.0f;
    rampComplete = true;
    HAL::FocTaskResume();
    Serial.printf("motor: hold uq=%.3fV (%s)\n", voltage, holdUqActive ? "q-axis" : "released");
}

void HAL_Board::motorHoldDaxis(float voltage)
{
    HAL::FocTaskPause();
    bldcMotor.torque_controller = TorqueControlType::voltage;
    holdUqActive = false;
    holdUqValue = 0.0f;

    if (voltage == 0.0f)
    {
        bldcMotor.controller = MotionControlType::velocity;
        bldcMotor.target = 0.0f;
        motor.target = 0.0f;
        holdUdActive = false;
    }
    else
    {
        bldcMotor.controller = MotionControlType::torque;
        bldcMotor.target = 0.0f;
        motor.target = 0.0f;
        holdUdValue = voltage;
        holdUdActive = true;
    }

    rampComplete = true;
    HAL::FocTaskResume();
    Serial.printf("motor: hold ud=%.3fV (%s)\n", voltage, holdUdActive ? "d-axis" : "released to velocity");
}

void HAL_Board::motorSetCurrentPid(float p, float i)
{
    if (!isnan(p))
    {
        bldcMotor.PID_current_q.P = p;
        bldcMotor.PID_current_d.P = p;
    }
    if (!isnan(i))
    {
        bldcMotor.PID_current_q.I = i;
        bldcMotor.PID_current_d.I = i;
    }
    bldcMotor.PID_current_q.limit = voltageLimitNow;
    bldcMotor.PID_current_d.limit = voltageLimitNow;
}

void HAL_Board::motorSetCurrentLimit(float amps)
{
    if (isnan(amps) || amps <= 0.0f)
    {
        return;
    }

    const float clamped = amps > HAL_MOTOR_CURRENT_MAX ? HAL_MOTOR_CURRENT_MAX : amps;
    HAL::FocTaskPause();
    currentLimitNow = clamped;
    bldcMotor.current_limit = clamped;
    bldcMotor.PID_velocity.limit = clamped;
    HAL::FocTaskResume();
    Serial.printf("limit: current %.2fA (velocity pid limit %.2f)\n", clamped, clamped);
}

void HAL_Board::motorSetFrictionFeedforward(float amps)
{
    if (isnan(amps) || amps < 0.0f)
    {
        return;
    }
    frictionFeedforward = amps;
    Serial.printf("loop: friction ff %.3fA\n", frictionFeedforward);
}

float HAL_Board::motorFrictionFeedforward() { return frictionFeedforward; }

void HAL_Board::motorSetVoltageLimit(float volts)
{
    if (isnan(volts) || volts <= 0.0f)
    {
        return;
    }

    const float clamped = volts > HAL_MOTOR_VOLTAGE_SUPPLY ? HAL_MOTOR_VOLTAGE_SUPPLY : volts;
    HAL::FocTaskPause();
    voltageLimitNow = clamped;
    bldcMotor.voltage_limit = clamped;
    bldcMotor.PID_current_q.limit = clamped;
    bldcMotor.PID_current_d.limit = clamped;
    HAL::FocTaskResume();
    Serial.printf("limit: voltage %.2fV (max duty %.2f)\n", clamped, clamped / HAL_MOTOR_VOLTAGE_SUPPLY);
}

void HAL_Board::motorSetVelocityPid(float p, float i)
{
    if (!isnan(p))
    {
        bldcMotor.PID_velocity.P = p;
        velocityKp = p;
    }
    if (!isnan(i))
    {
        bldcMotor.PID_velocity.I = i;
        velocityKi = i;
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
    resetOuterLoops();
    Serial.printf("tune: pid reset\n");
}

void HAL_Board::motorSetVelocityLpf(float lpf)
{
    if (!isnan(lpf) && lpf >= 0.0f)
    {
        bldcMotor.LPF_velocity.Tf = lpf;
        velocityFeedbackTf = lpf;
        velocityFeedbackFiltered = 0.0f;
    }
}

float HAL_Board::motorVelocityP() { return velocityKp; }

float HAL_Board::motorVelocityI() { return velocityKi; }

float HAL_Board::motorVelocityLpf() { return velocityFeedbackTf; }

void HAL_Board::motorSetAdcClkDiv(uint8_t div)
{
    if (div < 1 || div > 20)
    {
        return;
    }
    HAL::FocTaskPause();
    adcClkDivNow = div;
    REG_SET_FIELD(SENS_SAR_READER1_CTRL_REG, SENS_SAR1_CLK_DIV, div);
    if (motor.currentSenseReady)
    {
        samplerCalibrateOffsets();
    }
    HAL::FocTaskResume();
    Serial.printf("adc: clk_div %u, offsets %.0f/%.0f mV\n",
                  div,
                  phaseOffsetMv[0],
                  phaseOffsetMv[1]);
}

void HAL_Board::motorSetModulation(bool svpwm)
{
    useSvPwm = svpwm;
    applyModulation();
    Serial.printf("modulation: %s\n", useSvPwm ? "space vector (midpoint clamp)" : "sine");
}

void HAL_Board::motorSetHoldTuning(float bandDeg, float stiffness, float damping)
{
    (void)stiffness;
    (void)damping;

    if (isnan(bandDeg) || bandDeg <= 0.0f)
    {
        return;
    }

    angleDeadbandRad = bandDeg * 0.0174532925f;
    Serial.printf("hold: deadband %.2f deg\n", angleDeadbandRad * 57.2958f);
}

void HAL_Board::motorSetTorqueCurrent(bool enabled)
{
#if HAL_MOTOR_CURRENT_SENSE
    if (enabled && !motor.currentSenseReady)
    {
        Serial.printf("current: not ready, ignored\n");
        return;
    }

    HAL::FocTaskPause();
    holdUdActive = false;
    holdUqActive = false;

    if (enabled)
    {
        bldcMotor.linkCurrentSense(&phaseCurrentSampler);
        bldcMotor.torque_controller = TorqueControlType::foc_current;
        bldcMotor.controller = MotionControlType::velocity;
        bldcMotor.voltage_limit = voltageLimitNow;
        bldcMotor.current_limit = currentLimitNow;
        bldcMotor.PID_current_q.P = HAL_MOTOR_IQ_PID_P;
        bldcMotor.PID_current_q.I = HAL_MOTOR_IQ_PID_I;
        bldcMotor.LPF_current_q.Tf = HAL_MOTOR_IQ_LPF_TF;
        bldcMotor.PID_current_d.P = HAL_MOTOR_IQ_PID_P;
        bldcMotor.PID_current_d.I = HAL_MOTOR_IQ_PID_I;
        bldcMotor.LPF_current_d.Tf = HAL_MOTOR_IQ_LPF_TF;
        bldcMotor.PID_velocity.P = velocityKp;
        bldcMotor.PID_velocity.I = velocityKi;
        bldcMotor.LPF_velocity.Tf = HAL_MOTOR_VEL_LPF_TF_CURRENT;
        bldcMotor.PID_velocity.limit = HAL_MOTOR_PID_LIMIT_CURRENT;
        bldcMotor.controller = MotionControlType::torque;
        velocityLoop.target = bldcMotor.target;
        resetOuterLoops();
        velocityLoop.target = motor.mode == MOTOR::Mode::angle ? 0.0f : motor.target;
        outerLoop = motor.mode == MOTOR::Mode::angle ? OuterLoop::angle : OuterLoop::velocity;
        if (motor.mode == MOTOR::Mode::angle)
        {
            angleLoop.target = bldcMotor.target;
        }
    }
    else
    {
        bldcMotor.linkCurrentSense(nullptr);
        bldcMotor.torque_controller = TorqueControlType::voltage;
        bldcMotor.controller = MotionControlType::velocity;
        bldcMotor.voltage_limit = voltageLimitNow;
        bldcMotor.PID_velocity.P = velocityKp;
        bldcMotor.PID_velocity.I = velocityKi;
        bldcMotor.LPF_velocity.Tf = HAL_MOTOR_VEL_LPF_TF;
        bldcMotor.PID_velocity.limit = HAL_MOTOR_PID_LIMIT;
        outerLoop = OuterLoop::none;
    }

    bldcMotor.PID_velocity.reset();
    bldcMotor.PID_current_q.reset();
    bldcMotor.PID_current_d.reset();
    torqueCurrentEnabled = enabled;
    motor.torqueCurrent = enabled;

    HAL::FocTaskResume();

    Serial.printf("current: foc_current %s, Ilim %.2fA, iq PID P=%.1f I=%.0f\n",
           enabled ? "ON" : "OFF",
           HAL_MOTOR_CURRENT_LIMIT,
           HAL_MOTOR_IQ_PID_P,
           HAL_MOTOR_IQ_PID_I);
#else
    (void)enabled;
    Serial.printf("current: HAL_MOTOR_CURRENT_SENSE=0\n");
#endif
}

void HAL_Board::motorSamplePower()
{
#if HAL_MOTOR_CURRENT_SENSE
    if (!samplerReady)
    {
        return;
    }
    samplerReadPower();
#endif
}

void HAL_Board::motorSample()
{
#if HAL_MOTOR_CURRENT_SENSE
    if (!motor.enabled || !motor.currentSenseReady)
    {
        return;
    }

    const float maxDuty = phaseMaxDuty();
    const float windowUs = lowSideWindowUs(maxDuty);
    const float windowStartUs = maxDuty * kCarrierPeriodUs * 0.5f;
    const float windowEndUs = windowStartUs + windowUs;
    const float offsetUs = sampleDelayUs > 0 ? static_cast<float>(sampleDelayUs) : autoSampleOffsetUs(maxDuty);

    const uint32_t entryUs = micros();
    const uint32_t sinceValleyUs = entryUs - valleyMarkUs;
    if (sinceValleyUs < static_cast<uint32_t>(offsetUs))
    {
        delayMicroseconds(static_cast<uint32_t>(offsetUs) - sinceValleyUs);
    }

    const uint32_t adcStartUs = micros();
    if (static_cast<float>(adcStartUs - valleyMarkUs) > windowEndUs)
    {
        lateStarts++;
    }
    samplerPollAndRead();
    const uint32_t adcEndUs = micros();

    if (static_cast<float>(adcEndUs - valleyMarkUs) + HAL_MOTOR_CS_WINDOW_MARGIN_US > windowEndUs)
    {
        windowOverruns++;
        samplerHoldPrevious();
        motor.sampleDiscard = windowOverruns;
    }

    motor.dutyMax = maxDuty;
    motor.sampleWindowUs = windowUs;
    motor.glitchCount = rangeRejects;
    motor.sampleOverrun = windowOverruns;
    motor.sampleLate = lateStarts;
    motor.sampleDeferUs = adcStartUs - valleyMarkUs;
    motor.sampleOffsetUs = offsetUs;
    motor.sampleUs = adcEndUs - adcStartUs;
    if (motor.sampleUs > motor.sampleMaxUs)
    {
        motor.sampleMaxUs = motor.sampleUs;
    }
#endif
}

void HAL_Board::motorSampleProbe(uint16_t count)
{
#if HAL_MOTOR_CURRENT_SENSE
    if (!samplerReady || count == 0 || !motor.enabled)
    {
        Serial.printf("probe: need sampler ready and motor enabled\n");
        return;
    }
    if (count > HAL_MOTOR_PROBE_MAX)
    {
        count = HAL_MOTOR_PROBE_MAX;
    }

    HAL::FocTaskPause();
    delay(5);
    motorWaitValley();

    const uint32_t startUs = micros();
    for (uint16_t index = 0; index < count; index++)
    {
        probeRaw[index] = readChannelRaw(0);
        probeGapUs[index] = static_cast<uint16_t>(micros() - startUs);
    }
    const uint32_t spanUs = micros() - startUs;

    Serial.printf("probe: %u pts / %luus, carrier %luus, phase A raw (offset %.0f mV)\n",
           count,
           static_cast<unsigned long>(spanUs),
           static_cast<unsigned long>(1000000UL / HAL_MOTOR_PWM_FREQUENCY),
           phaseOffsetMv[0]);
    for (uint16_t index = 0; index < count; index++)
    {
        Serial.printf("  t=%3uus raw=%4u%s\n",
               probeGapUs[index],
               probeRaw[index],
               index == 0 ? "  <- valley" : "");
    }
    HAL::FocTaskResume();
#else
    (void)count;
    Serial.printf("probe: HAL_MOTOR_CURRENT_SENSE=0\n");
#endif
}

void HAL_Board::motorSetSampleDelay(float us)
{
    if (isnan(us) || us < 0.0f)
    {
        return;
    }

    const uint32_t limit = static_cast<uint32_t>(1000000UL / HAL_MOTOR_PWM_FREQUENCY);
    sampleDelayUs = static_cast<uint32_t>(us) > limit ? limit : static_cast<uint32_t>(us);

    if (sampleDelayUs == 0)
    {
        Serial.printf("tune: sample_delay=auto (window centred by duty), carrier %luus\n",
               static_cast<unsigned long>(limit));
        return;
    }

    Serial.printf("tune: sample_delay=%luus of %luus carrier (manual override)\n",
           static_cast<unsigned long>(sampleDelayUs),
           static_cast<unsigned long>(limit));
}

void HAL_Board::motorScanWindow(uint16_t cycles)
{
#if HAL_MOTOR_CURRENT_SENSE
    if (!samplerReady || !motor.enabled)
    {
        Serial.printf("scan: need sampler ready and motor enabled\n");
        return;
    }
    if (cycles == 0)
    {
        cycles = HAL_MOTOR_CS_SCAN_CYCLES;
    }

    HAL::FocTaskPause();
    bldcMotor.setPhaseVoltage(0.0f, HAL_MOTOR_CS_SCAN_UD, bldcMotor.electricalAngle());
    delay(HAL_MOTOR_CS_SCAN_SETTLE_MS);

    const uint32_t periodUs = 1000000UL / HAL_MOTOR_PWM_FREQUENCY;
    const uint32_t stepUs = 2;
    const uint8_t rows = static_cast<uint8_t>(periodUs / stepUs);
    const float maxDuty = phaseMaxDuty();

    Serial.printf("scan: ud=%.2fV expect %.3fA | valley+t sweep 0..%luus step %luu x %u\n",
           HAL_MOTOR_CS_SCAN_UD,
           HAL_MOTOR_CS_SCAN_UD / HAL_MOTOR_PHASE_RESISTANCE,
           static_cast<unsigned long>(periodUs),
           static_cast<unsigned long>(stepUs),
           cycles);
    Serial.printf("scan: duty %.2f/%.2f/%.2f max %.2f -> window %.1fus, auto offset %.1fus\n",
           pwmDriver.dc_a,
           pwmDriver.dc_b,
           pwmDriver.dc_c,
           maxDuty,
           lowSideWindowUs(maxDuty),
           autoSampleOffsetUs(maxDuty));

    for (uint8_t ch = 0; ch < kPhaseCount; ch++)
    {
        Serial.printf("scan: phase %c offset %.0fmV\n", ch == 0 ? 'A' : 'B', phaseOffsetMv[ch]);

        for (uint8_t row = 0; row < rows; row++)
        {
            const uint32_t delayUs = static_cast<uint32_t>(row) * stepUs;
            uint32_t sum = 0;
            uint16_t count = 0;
            uint16_t rawMin = kAdcFullScale;
            uint16_t rawMax = 0;

            for (uint16_t n = 0; n < cycles; n++)
            {
                motorWaitValley();
                if (delayUs != 0)
                {
                    delayMicroseconds(delayUs);
                }
                const uint16_t raw = readChannelRaw(ch);
                if (raw == kAdcTimeout)
                {
                    continue;
                }
                sum += raw;
                count++;
                if (raw < rawMin)
                {
                    rawMin = raw;
                }
                if (raw > rawMax)
                {
                    rawMax = raw;
                }
            }

            if (count == 0)
            {
                continue;
            }

            const float meanMv = static_cast<float>(sum) / static_cast<float>(count) * kAdcReferenceMv / kAdcFullScale;
            const float meanAmps = (phaseOffsetMv[ch] - meanMv) / HAL_MOTOR_CS_MV_PER_AMP;
            const float minAmps =
                (phaseOffsetMv[ch] - static_cast<float>(rawMax) * kAdcReferenceMv / kAdcFullScale) /
                HAL_MOTOR_CS_MV_PER_AMP;
            const float maxAmps =
                (phaseOffsetMv[ch] - static_cast<float>(rawMin) * kAdcReferenceMv / kAdcFullScale) /
                HAL_MOTOR_CS_MV_PER_AMP;
            Serial.printf("  t=%2luus i=%+.3f swing %+.3f..%+.3f\n",
                   static_cast<unsigned long>(delayUs),
                   meanAmps,
                   minAmps,
                   maxAmps);
        }
    }

    bldcMotor.setPhaseVoltage(0.0f, 0.0f, bldcMotor.electricalAngle());
    HAL::FocTaskResume();
#else
    (void)cycles;
    Serial.printf("scan: HAL_MOTOR_CURRENT_SENSE=0\n");
#endif
}

void HAL_Board::motorSetAnglePid(float p)
{
    if (!isnan(p))
    {
        bldcMotor.P_angle.P = p;
        angleKp = p;
    }
    bldcMotor.P_angle.limit = HAL_MOTOR_ANGLE_PID_LIMIT;
}

float HAL_Board::motorAngleP() { return angleKp; }

void HAL_Board::motorSetTorque(float amps)
{
    HAL::FocTaskPause();
    holdUdActive = false;
    bldcMotor.controller = MotionControlType::torque;
    bldcMotor.target = amps;
    motor.target = amps;
    rampComplete = true;

    if (torqueCurrentEnabled)
    {
        bldcMotor.torque_controller = TorqueControlType::foc_current;
        bldcMotor.voltage_limit = torqueVoltageLimit();
        outerLoop = OuterLoop::none;
        activeMode = MOTOR::Mode::torqueCurrent;
        motor.mode = activeMode;
        HAL::FocTaskResume();
        Serial.printf("motor: torque %.3fA via current loop, Ilim %.2fA\n", amps, bldcMotor.current_limit);
        return;
    }

    outerLoop = OuterLoop::none;

    bldcMotor.torque_controller = TorqueControlType::voltage;
    bldcMotor.voltage_limit = torqueVoltageLimit();
    activeMode = MOTOR::Mode::torqueVoltage;
    motor.mode = activeMode;
    HAL::FocTaskResume();
    Serial.printf("motor: torque %.3fA via voltage | Rs %.2f KV %.0f Ulim %.1fV bemf %.3f\n",
           amps,
           bldcMotor.phase_resistance,
           bldcMotor.KV_rating,
           torqueVoltageLimit(),
           bldcMotor.voltage_bemf);
}

void HAL_Board::motorSetAngleTarget(float deltaRad)
{
    HAL::FocTaskPause();
    holdUdActive = false;
    bldcMotor.voltage_limit = voltageLimitNow;
    bldcMotor.P_angle.P = HAL_MOTOR_ANGLE_PID_P;
    bldcMotor.P_angle.limit = HAL_MOTOR_ANGLE_PID_LIMIT;
    bldcMotor.voltage_limit = voltageLimitNow;
    const float baseAngle = unwrappedAngle;
    const float absoluteTarget = baseAngle + deltaRad;
    bldcMotor.target = absoluteTarget;
    motor.target = absoluteTarget;

    if (torqueCurrentEnabled)
    {
        bldcMotor.controller = MotionControlType::torque;
        bldcMotor.torque_controller = TorqueControlType::foc_current;
        angleLoop.target = absoluteTarget;
        angleLoop.integral = 0.0f;
        velocityLoop.integral = 0.0f;
        outerLoop = OuterLoop::angle;
    }
    else
    {
        bldcMotor.controller = MotionControlType::angle;
        outerLoop = OuterLoop::none;
    }
    activeMode = MOTOR::Mode::angle;
    motor.mode = activeMode;
    rampComplete = true;
    HAL::FocTaskResume();
    Serial.printf("motor: angle %+.3f rad (%+.1f deg) from %.3f rad\n",
           deltaRad,
           deltaRad * 57.2958f,
           baseAngle);
}

void HAL_Board::motorSetVelocityIntegralLimit(float amps)
{
    if (isnan(amps) || amps <= 0.0f) return;
    velocityIntegralLimit = amps;
    Serial.printf("loop: integral limit %.3fA\n", velocityIntegralLimit);
}

void HAL_Board::motorSetVelocitySource(bool usePll)
{
    usePllVelocity = usePll;
    velocityPrimed = false;
    Serial.printf("loop: velocity source %s\n", usePll ? "encoder PLL" : "own 8ms window");
}

void HAL_Board::motorSetVelocityWindow(uint16_t samples)
{
    const uint8_t clamped = samples < 2 ? 2 : (samples > kVelocityWindowMax ? kVelocityWindowMax : static_cast<uint8_t>(samples));
    velocityWindow = clamped;
    velocityPrimed = false;
    Serial.printf("loop: velocity window %u samples (%ums)\n",
                  clamped,
                  clamped * HAL_FOC_OUTER_DIVIDER * 1000 / HAL_MOTOR_PWM_FREQUENCY);
}

void HAL_Board::motorTraceStride(uint16_t stride)
{
    traceStride = stride < 1 ? 1 : (stride > 100 ? 100 : stride);
    Serial.printf("trace: stride %u -> %dHz\n", traceStride, HAL_MOTOR_PWM_FREQUENCY / traceStride);
}

void HAL_Board::motorTraceStart(uint16_t samples)
{
    if (samples == 0)
    {
        samples = 512;
    }
    if (samples > kTraceMax)
    {
        samples = kTraceMax;
    }

    traceReady = false;
    traceCount = 0;
    traceStrideCount = 0;
    traceLimit = samples;
    traceActive = true;

    Serial.printf("trace: %u samples at %dHz (%ums window)\n",
                  samples,
                  HAL_MOTOR_PWM_FREQUENCY / traceStride,
                  samples * traceStride * 1000 / HAL_MOTOR_PWM_FREQUENCY);
}

void HAL_Board::motorTracePoll()
{
    if (!traceReady)
    {
        return;
    }
    traceReady = false;

    const uint16_t count = traceCount;
    Serial.printf("trace begin n=%u\n", count);
    for (uint16_t index = 0; index < count; index++)
    {
        Serial.printf("%d %d %d %d\n",
                      traceBuf[index].degreeCenti,
                      traceBuf[index].velocityCenti,
                      traceBuf[index].currentMilli,
                      traceBuf[index].commandMilli);
    }
    Serial.printf("trace end\n");
}

void HAL_Board::motorDumpPwm()
{
    if (samplerDev == nullptr)
    {
        Serial.printf("pwm: no dev\n");
        return;
    }

    HAL::FocTaskPause();
    delay(2);

    const uint32_t cfg0 = REG_READ(MCPWM_TIMER0_CFG0_REG(samplerUnitIndex));
    const uint32_t cfg1 = REG_READ(MCPWM_TIMER0_CFG1_REG(samplerUnitIndex));
    const uint32_t status = REG_READ(MCPWM_TIMER0_STATUS_REG(samplerUnitIndex));
    const uint32_t statusReg = MCPWM_TIMER0_STATUS_REG(samplerUnitIndex);

    const uint32_t prescale = cfg1 & 0xFFu;
    const uint32_t period = (cfg1 >> 8) & 0xFFFFu;
    const float realHz = 80000000.0f / (2.0f * static_cast<float>(prescale + 1) * static_cast<float>(period + 1));

    Serial.printf("pwm: cfg0=0x%08lX cfg1=0x%08lX status=0x%08lX\n",
           static_cast<unsigned long>(cfg0),
           static_cast<unsigned long>(cfg1),
           static_cast<unsigned long>(status));
    Serial.printf("pwm: prescale=%lu period=%lu -> %.0fHz carrier | target %d, divider %d\n",
           static_cast<unsigned long>(prescale),
           static_cast<unsigned long>(period),
           realHz,
           HAL_MOTOR_PWM_FREQUENCY,
           HAL_FOC_TEP_DIVIDER);

    uint32_t flips = 0;
    uint32_t prev = (status & MCPWM_TIMER0_DIRECTION) != 0 ? 1u : 0u;
    const uint32_t startUs = micros();
    for (uint32_t index = 0; index < 200000u; index++)
    {
        const uint32_t dir = (REG_READ(statusReg) & MCPWM_TIMER0_DIRECTION) != 0 ? 1u : 0u;
        if (dir != prev)
        {
            flips++;
            prev = dir;
        }
    }
    const uint32_t spanUs = micros() - startUs;
    const float toggleHz = spanUs > 0 ? static_cast<float>(flips) * 1000000.0f / static_cast<float>(spanUs) : 0.0f;

    Serial.printf("pwm: %lu flips in %luus -> toggle %.0fHz, carrier %.0fHz, spin %.0fns\n",
           static_cast<unsigned long>(flips),
           static_cast<unsigned long>(spanUs),
           toggleHz,
           toggleHz * 0.5f,
           spanUs > 0 ? static_cast<float>(spanUs) * 1000.0f / 200000.0f : 0.0f);
    Serial.printf("pwm: spin limit %lu covers %.0fus at that rate\n",
           static_cast<unsigned long>(kTepSpinLimit),
           static_cast<float>(kTepSpinLimit) * (spanUs > 0 ? static_cast<float>(spanUs) / 200000.0f : 0.0f));

    const uint32_t t0 = micros();
    const uint32_t t1 = micros();
    volatile float acc = 0.0f;
    const uint32_t t2 = micros();
    for (uint32_t index = 0; index < 20000u; index++)
    {
        acc += sinf(static_cast<float>(index) * 0.0001f);
    }
    const uint32_t t3 = micros();
    Serial.printf("cpu: clk %luMHz | micros pair %luus | 20000 sinf %luus (%.1fns each) acc=%.2f\n",
           static_cast<unsigned long>(esp_clk_cpu_freq() / 1000000UL),
           static_cast<unsigned long>(t1 - t0),
           static_cast<unsigned long>(t3 - t2),
           static_cast<float>(t3 - t2) * 1000.0f / 20000.0f,
           acc);

    Sensor* encSensor = HAL::EncoderSensorPtr();
    if (encSensor != nullptr)
    {
        const uint32_t t4 = micros();
        for (uint32_t index = 0; index < 100u; index++)
        {
            encSensor->update();
        }
        const uint32_t t5 = micros();
        Serial.printf("enc: sensor update %.2fus each (spi read path)\n",
               static_cast<float>(t5 - t4) / 100.0f);
    }

    const uint32_t t6 = micros();
    for (uint32_t index = 0; index < 200u; index++)
    {
        bldcMotor.loopFOC();
    }
    const uint32_t t7 = micros();
    Serial.printf("foc: loopFOC %.2fus each\n", static_cast<float>(t7 - t6) / 200.0f);

    const uint32_t t8 = micros();
    for (uint32_t index = 0; index < 200u; index++)
    {
        bldcMotor.move();
    }
    const uint32_t t9 = micros();
    Serial.printf("foc: move %.2fus each\n", static_cast<float>(t9 - t8) / 200.0f);

    const uint32_t t10 = micros();
    for (uint32_t index = 0; index < 1000u; index++)
    {
        pwmDriver.setPwm(0.5f, 0.5f, 0.5f);
    }
    const uint32_t t11 = micros();
    Serial.printf("pwm: setPwm %.2fus each\n",
           static_cast<float>(t11 - t10) / 1000.0f);

    const uint32_t t12 = micros();
    bldcMotor.setPhaseVoltage(0.5f, 0.0f, 1.0f);
    const uint32_t t13 = micros();
    Serial.printf("foc: setPhaseVoltage %.2fus (sincos + clarke + 3 duty writes)\n",
           static_cast<float>(t13 - t12));

    sarBeginRtc();
    const uint8_t clockDivisors[4] = {1, 2, 4, 8};
    for (uint8_t slot = 0; slot < 4; slot++)
    {
        REG_SET_FIELD(SENS_SAR_READER1_CTRL_REG, SENS_SAR1_CLK_DIV, clockDivisors[slot]);
        delayMicroseconds(20);

        uint32_t spinTotal = 0;
        volatile uint16_t sink = 0;
        const uint32_t startUs = micros();
        for (uint32_t index = 0; index < 2000u; index++)
        {
            SET_PERI_REG_BITS(SENS_SAR_MEAS1_CTRL2_REG, SENS_SAR1_EN_PAD, 1u << phaseChannels[0], SENS_SAR1_EN_PAD_S);
            SET_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_FORCE | SENS_MEAS1_START_SAR);
            uint32_t spins = 0;
            while ((REG_READ(SENS_SAR_MEAS1_CTRL2_REG) & SENS_MEAS1_DONE_SAR) == 0 && spins < kAdcSpinLimit)
            {
                spins++;
            }
            sink = static_cast<uint16_t>(REG_READ(SENS_SAR_MEAS1_CTRL2_REG) & SENS_MEAS1_DATA_SAR);
            CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_SAR);
            spinTotal += spins;
        }
        const uint32_t elapsed = micros() - startUs;
        (void)sink;

        Serial.printf("adc: clk_div=%u  %.2fus/conv  avg_spins %.0f\n",
               clockDivisors[slot],
               static_cast<float>(elapsed) / 2000.0f,
               static_cast<float>(spinTotal) / 2000.0f);
    }
    REG_SET_FIELD(SENS_SAR_READER1_CTRL_REG, SENS_SAR1_CLK_DIV, HAL_MOTOR_CS_SAR_CLK_DIV);

    {
        const uint8_t benchChannel = phaseChannels[0];

        for (uint8_t mode = 0; mode < 3; mode++)
        {
            if (mode == 0)
            {
                sarBeginRtc();
            }
            else if (mode == 2)
            {
                SET_PERI_REG_MASK(SENS_SAR_MEAS1_MUX_REG, SENS_SAR1_DIG_FORCE);
            }
            else
            {
                CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_MUX_REG, SENS_SAR1_DIG_FORCE);
            }
            delayMicroseconds(200);

            uint32_t sum = 0;
            uint32_t good = 0;
            const uint32_t benchStart = micros();
            for (uint32_t index = 0; index < 500u; index++)
            {
                int raw = 0;
                if (mode == 0)
                {
                    const uint16_t rtc = sarConvert(benchChannel);
                    raw = (rtc == kAdcTimeout) ? -1 : static_cast<int>(rtc);
                }
                else
                {
                    raw = adc1_get_raw(static_cast<adc1_channel_t>(benchChannel));
                }
                if (raw >= 0)
                {
                    sum += static_cast<uint32_t>(raw);
                    good++;
                }
            }
            const uint32_t benchElapsed = micros() - benchStart;

            Serial.printf("adc path %u (%s): %.2fus/conv  avg raw %lu  ok %lu/500\n",
                   mode,
                   mode == 0 ? "rtc direct" : (mode == 1 ? "adc1_get_raw rtc" : "adc1_get_raw digital"),
                   static_cast<float>(benchElapsed) / 500.0f,
                   static_cast<unsigned long>(good > 0 ? sum / good : 0),
                   static_cast<unsigned long>(good));
        }

        SET_PERI_REG_MASK(SENS_SAR_MEAS1_MUX_REG, SENS_SAR1_DIG_FORCE);
        (void)adc1_get_raw(static_cast<adc1_channel_t>(benchChannel));
        delayMicroseconds(200);
        const uint32_t dumpOffsets[12] = {0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C, 0x20, 0x28, 0x64, 0x70};
        for (uint8_t slot = 0; slot < 12; slot++)
        {
            const uint32_t value = REG_READ(DR_REG_APB_SARADC_BASE + dumpOffsets[slot]);
            Serial.printf("saradc[0x%02lX] = 0x%08lX\n",
                   static_cast<unsigned long>(dumpOffsets[slot]),
                   static_cast<unsigned long>(value));
        }
        Serial.printf("sens meas1_mux=0x%08lX reader1_ctrl=0x%08lX\n",
               static_cast<unsigned long>(REG_READ(SENS_SAR_MEAS1_MUX_REG)),
               static_cast<unsigned long>(REG_READ(SENS_SAR_READER1_CTRL_REG)));

        CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_MUX_REG, SENS_SAR1_DIG_FORCE);
        sarBeginRtc();
        (void)benchChannel;
    }

    HAL::FocTaskResume();
}

void HAL_Board::motorWaitValley()
{
#if HAL_MOTOR_CURRENT_SENSE
    if (samplerDev == nullptr)
    {
        delayMicroseconds(40);
        return;
    }

    const uint32_t statusReg = MCPWM_TIMER0_STATUS_REG(samplerUnitIndex);
    uint32_t prevDir = (REG_READ(statusReg) & MCPWM_TIMER0_DIRECTION) != 0 ? 1u : 0u;
    uint32_t spins = 0;

    while (spins < kTepSpinLimit)
    {
        const uint32_t dir = (REG_READ(statusReg) & MCPWM_TIMER0_DIRECTION) != 0 ? 1u : 0u;
        if (prevDir == 1u && dir == 0u)
        {
            syncWaitCount++;
            if (++pollDividerCount >= HAL_FOC_TEP_DIVIDER)
            {
                pollDividerCount = 0;
                valleyMarkUs = micros();
                motor.tepSpins = spins;
                if (spins > motor.tepSpinsMax)
                {
                    motor.tepSpinsMax = spins;
                }
                return;
            }
        }
        prevDir = dir;
        spins++;
    }
    motor.tepMiss++;
    motor.tepSpins = spins;
#else
    delayMicroseconds(40);
#endif
}
