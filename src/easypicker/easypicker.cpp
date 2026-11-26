#include "easypicker.h"
#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "hal/hal.h"
#include "hal/hal_board/hal_board.h"
#include "hal/hal_board/hal_config.h"
#include <soc/sens_reg.h>

extern bool __adcAttachPin(uint8_t pin);
extern uint16_t adcRead(uint8_t pin);

namespace
{
    constexpr uint32_t kImuPrintIntervalMs = 200;
    uint32_t encoderPrintIntervalMs = 500;
    constexpr uint32_t kMotorPrintIntervalMs = 500;
    constexpr uint32_t kCanStatusIntervalMs = 1000;
    constexpr uint32_t kPowerPrintIntervalMs = 1000;
    constexpr uint32_t kRgbStepIntervalMs = 40;
    constexpr uint32_t kMotorEnableDelayMs = 2000;

    constexpr uint8_t kCmdGetCurrent = 0x21;
    constexpr uint8_t kCmdGetVelocity = 0x22;
    constexpr uint8_t kCmdGetPosition = 0x23;

    uint32_t lastImuPrintMs = 0;
    uint32_t lastEncoderPrintMs = 0;
    uint32_t lastMotorPrintMs = 0;
    uint32_t lastCanStatusMs = 0;
    uint32_t lastPowerPrintMs = 0;
    uint32_t lastRgbStepMs = 0;
    uint16_t rgbHue = 0;
    bool motorEnableIssued = false;
    bool printEnabled = true;

    RGB::Color hueToColor(uint16_t hue)
    {
        const uint8_t sector = static_cast<uint8_t>((hue >> 8) * 6 / 256);
        const uint8_t offset = static_cast<uint8_t>(((hue >> 8) * 6) % 256);

        switch (sector)
        {
            case 0:
                return {255, offset, 0};
            case 1:
                return {static_cast<uint8_t>(255 - offset), 255, 0};
            case 2:
                return {0, 255, offset};
            case 3:
                return {0, static_cast<uint8_t>(255 - offset), 255};
            case 4:
                return {offset, 0, 255};
            default:
                return {255, 0, static_cast<uint8_t>(255 - offset)};
        }
    }

    void updateRgb()
    {
        rgbHue += 64;
        HAL::RgbSetAll(hueToColor(rgbHue));
        HAL::RgbShow();
    }

    void printPower()
    {
        auto& power = HAL::GetPowerData();
        printf("power: vin %.2fV (%.0fmV) | ntc %.0f ohm | %.1fC\n",
               power.vinVolts,
               power.vinMillivolts,
               power.ntcOhm,
               power.temperatureC);
    }

    float wrapDegrees(float degrees)
    {
        float wrapped = fmodf(degrees + 180.0f, 360.0f);
        if (wrapped < 0.0f)
        {
            wrapped += 360.0f;
        }
        return wrapped - 180.0f;
    }

    void putFloat(uint8_t* out, float value) { memcpy(out, &value, sizeof(value)); }

    void printImu()
    {
        auto& imu = HAL::GetImuData();
        if (!imu.present)
        {
            printf("imu missing\n");
            return;
        }

        printf("acc %+6.2f %+6.2f %+6.2f | gyr %+7.2f %+7.2f %+7.2f | rpy %+7.1f %+7.1f %+7.1f | %5.1fC\n",
               imu.accelX,
               imu.accelY,
               imu.accelZ,
               imu.gyroX,
               imu.gyroY,
               imu.gyroZ,
               imu.roll,
               imu.pitch,
               wrapDegrees(imu.yaw),
               imu.temperature);
    }

    void printCanFrame(const CAN::Frame& frame)
    {
        const uint8_t node = static_cast<uint8_t>(frame.id >> 7);
        const uint8_t command = static_cast<uint8_t>(frame.id & 0x7F);

        printf("can rx id=0x%03lX%s dlc=%u data=", (unsigned long)frame.id, frame.extended ? "(ext)" : "", frame.length);
        for (uint8_t index = 0; index < frame.length; index++)
        {
            printf("%02X ", frame.data[index]);
        }
        printf("| node=%u cmd=0x%02X\n", node, command);
    }

    void printCanStatus()
    {
        auto& stats = HAL::GetCanStats();
        if (!stats.installed)
        {
            printf("can missing\n");
            return;
        }

        printf("can %s tx=%lu rx=%lu tec=%lu rec=%lu recover=%lu\n",
               stats.state,
               (unsigned long)stats.txCount,
               (unsigned long)stats.rxCount,
               (unsigned long)stats.txErrorCounter,
               (unsigned long)stats.rxErrorCounter,
               (unsigned long)stats.recoverCount);
    }

#if HAL_CAN_DUMMY_MOTOR
    void replyDummyMotor(const CAN::Frame& query)
    {
        const uint8_t node = static_cast<uint8_t>(query.id >> 7);
        const uint8_t command = static_cast<uint8_t>(query.id & 0x7F);

        if (node != 0 && node != HAL::GetCanNodeId())
        {
            printf("can: ignore id=0x%03lX, node %u is not ours (we are %u)\n",
                   (unsigned long)query.id,
                   node,
                   HAL::GetCanNodeId());
            return;
        }

        if (command < kCmdGetCurrent || command > kCmdGetPosition)
        {
            printf("can: ignore cmd 0x%02X, only 0x21-0x23 answered\n", command);
            return;
        }

        auto& encoder = HAL::GetEncoderData();

        CAN::Frame reply;
        reply.id = (static_cast<uint32_t>(HAL::GetCanNodeId()) << 7) | command;
        reply.length = 8;
        memset(reply.data, 0, sizeof(reply.data));

        switch (command)
        {
            case kCmdGetPosition:
            {
                const float revolutions = encoder.angleDeg / 360.0f;
                putFloat(reply.data, revolutions);
                printf("can: reply pos %.3f rev (enc %u)\n", revolutions, encoder.rawAngle);
                break;
            }
            case kCmdGetVelocity:
            {
                const float rps = encoder.velocityRevPerSec;
                putFloat(reply.data, rps);
                printf("can: reply vel %.3f rev/s\n", rps);
                break;
            }
            case kCmdGetCurrent:
                putFloat(reply.data, 0.0f);
                printf("can: reply cur 0.000 A (no sense yet)\n");
                break;
            default:
                return;
        }

        reply.data[4] = 1;

        if (!HAL::CanSend(reply))
        {
            printf("can: reply tx failed, no ack on bus\n");
        }
    }
#endif

    void printMotor()
    {
        auto& motor = HAL::GetMotorData();
        if (!motor.installed)
        {
            printf("motor: not initialized (scaffolding)\n");
            return;
        }

        printf("motor: enabled=%d tgt=%.2f | vq=%+.2f | win avg=%+.3f min=%+.3f max=%+.3f n=%u | cyc=%luus\n",
               motor.enabled ? 1 : 0,
               motor.target,
               motor.voltageQ,
               motor.windowAvg,
               motor.windowMin,
               motor.windowMax,
               motor.windowSamples,
               (unsigned long)motor.cycleMaxUs);
    }

    void printEncoder()
    {
        auto& enc = HAL::GetEncoderData();
        auto& motor = HAL::GetMotorData();
        if (!enc.installed)
        {
            printf("enc: not initialized\n");
            return;
        }

        const float targetRev = motor.target / 6.2831853f;
        printf("enc: deg=%7.2f | lib=%+6.3f meas=%+6.3f tgt=%+6.3f rev/s | vq=%+.3f | i=%+.2f/%+.2f/%+.2fA magnet=%d\n",
               enc.angleDeg,
               motor.velocity / 6.2831853f,
               enc.measuredRevPerSec,
               targetRev,
               motor.voltageQ,
               motor.currentA,
               motor.currentB,
               motor.currentC,
               enc.magnetDetected ? 1 : 0);
    }

    void pollCan()
    {
        HAL::CanUpdate();

        CAN::Frame frame;
        while (HAL::CanTakeLastRx(frame))
        {
            printCanFrame(frame);
#if HAL_CAN_DUMMY_MOTOR
            replyDummyMotor(frame);
#endif
        }
    }

    void handleTuningLine(Stream& out, const char* line)
    {
        const char key = line[0];
        const float value = atof(line + 1);

        switch (key)
        {
            case 'p':
            case 'P':
                HAL::MotorSetVelocityPid(value, NAN);
                out.printf("tune: P=%.4f\n", value);
                break;
            case 'i':
            case 'I':
                HAL::MotorSetVelocityPid(NAN, value);
                out.printf("tune: I=%.4f\n", value);
                break;
            case 'v':
            case 'V':
                HAL::MotorSetTarget(value * 6.2831853f);
                out.printf("tune: target=%.3f rev/s\n", value);
                break;
            case 't':
            case 'T':
                HAL::MotorSetTarget(value);
                out.printf("tune: target=%.3f rad/s\n", value);
                break;
            case 'd':
            case 'D':
                out.printf("tune: P=%.4f I=%.4f lpf=%.4f\n",
                           HAL::MotorVelocityP(),
                           HAL::MotorVelocityI(),
                           HAL::MotorVelocityLpf());
                break;
            case 's':
            case 'S':
            {
                auto& motor = HAL::GetMotorData();
                auto& enc = HAL::GetEncoderData();
                out.printf("state: enable=%d vq=%+.3f win avg=%+.3f min=%+.3f max=%+.3f deg=%7.2f\n",
                           motor.enabled ? 1 : 0,
                           motor.voltageQ,
                           motor.windowAvg,
                           motor.windowMin,
                           motor.windowMax,
                           enc.angleDeg);
                break;
            }
            case 'e':
            case 'E':
                HAL::MotorSetEnabled(value != 0.0f);
                out.printf("tune: enabled=%d\n", value != 0.0f ? 1 : 0);
                break;
            case 'q':
            case 'Q':
                printEnabled = value != 0.0f;
                out.printf("tune: prints %s\n", printEnabled ? "on" : "off");
                break;
            case 'f':
            case 'F':
                HAL::MotorSetVelocityLpf(value);
                out.printf("tune: lpf=%.4f\n", value);
                break;
            case 'g':
            case 'G':
            {
                const float clamped = value < 20.0f ? 20.0f : (value > 2000.0f ? 2000.0f : value);
                encoderPrintIntervalMs = static_cast<uint32_t>(clamped);
                out.printf("tune: enc_print=%lums\n", (unsigned long)encoderPrintIntervalMs);
                break;
            }
            case 'k':
            case 'K':
            {
                const uint8_t pins[3] = {HAL_PIN_MOTOR_SOA, HAL_PIN_MOTOR_SOB, HAL_PIN_MOTOR_SOC};
                const uint8_t chans[3] = {0, 1, 8};
                uint32_t timeouts = 0;
                uint16_t lowVal[3] = {4095, 4095, 4095};
                uint16_t highVal[3] = {0, 0, 0};
                uint32_t sum[3] = {0, 0, 0};
                const uint16_t rounds = 2000;
                for (uint16_t round = 0; round < rounds; round++)
                {
                    for (uint8_t i = 0; i < 3; i++)
                    {
                        CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_SAR_M);
                        SET_PERI_REG_BITS(SENS_SAR_MEAS1_CTRL2_REG, SENS_SAR1_EN_PAD, (1u << chans[i]), SENS_SAR1_EN_PAD_S);
                        SET_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_SAR_M);
                        uint32_t guard = 0;
                        while ((GET_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_DONE_SAR) == 0) && guard < 20000u)
                        {
                            guard++;
                        }
                        if (guard >= 20000u)
                        {
                            timeouts++;
                            continue;
                        }
                        const uint16_t raw = READ_PERI_REG(SENS_SAR_MEAS1_CTRL2_REG) & 0x0FFFu;
                        sum[i] += raw;
                        if (raw < lowVal[i]) lowVal[i] = raw;
                        if (raw > highVal[i]) highVal[i] = raw;
                    }
                }
                CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_SAR_M);
                out.printf("adc stress: rounds=%u timeouts=%lu\n", rounds, (unsigned long)timeouts);
                for (uint8_t i = 0; i < 3; i++)
                {
                    out.printf("adc stress: SO%c ch=%u avg=%u min=%u max=%u %.0fmV~%.0fmV\n",
                               'A' + i,
                               chans[i],
                               (unsigned)(sum[i] / rounds),
                               lowVal[i],
                               highVal[i],
                               lowVal[i] * 3300 / 4095,
                               highVal[i] * 3300 / 4095);
                }
                fflush(stdout);
                break;
            }
            case 'w':
            case 'W':
            {
                out.print("adc bit sweep (EN_PAD bit -> raw/mV):\n");
                for (uint8_t pin = 1; pin <= 10; pin++)
                {
                    __adcAttachPin(pin);
                }
                out.printf("official: p1=%dmV p2=%dmV p9=%dmV p8=%dmV p10=%dmV\n",
                           analogReadMilliVolts(1),
                           analogReadMilliVolts(2),
                           analogReadMilliVolts(9),
                           analogReadMilliVolts(8),
                           analogReadMilliVolts(10));
                fflush(stdout);
                for (uint8_t bit = 0; bit < 12; bit++)
                {
                    CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_SAR_M);
                    SET_PERI_REG_BITS(SENS_SAR_MEAS1_CTRL2_REG, SENS_SAR1_EN_PAD, (1u << bit), SENS_SAR1_EN_PAD_S);
                    SET_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_SAR_M);
                    uint32_t guard = 0;
                    while ((GET_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_DONE_SAR) == 0) && guard < 20000u)
                    {
                        guard++;
                    }
                    const uint16_t raw = READ_PERI_REG(SENS_SAR_MEAS1_CTRL2_REG) & 0x0FFFu;
                    out.printf("bit=%-2u raw=%4u %4umV%s\n",
                               bit,
                               raw,
                               raw * 3300 / 4095,
                               guard >= 20000u ? "  TIMEOUT" : "");
                    fflush(stdout);
                }
                CLEAR_PERI_REG_MASK(SENS_SAR_MEAS1_CTRL2_REG, SENS_MEAS1_START_SAR_M);
                break;
            }
            case 'y':
            case 'Y':
            {
                const uint8_t pins[3] = {HAL_PIN_MOTOR_SOA, HAL_PIN_MOTOR_SOB, HAL_PIN_MOTOR_SOC};
                const bool attach = value != 0.0f;
                out.printf("adc probe: attach=%d\n", attach ? 1 : 0);
                fflush(stdout);
                for (uint8_t i = 0; i < 3; i++)
                {
                    if (attach)
                    {
                        __adcAttachPin(pins[i]);
                    }
                    const uint16_t raw = adcRead(pins[i]);
                    const uint16_t mask12 = raw & 0x0FFFu;
                    out.printf("adc probe: pin=%u ch=%d raw=%u low12=%u | raw=%dmV low12=%dmV | official=%dmV\n",
                               pins[i],
                               digitalPinToAnalogChannel(pins[i]),
                               raw,
                               mask12,
                               raw * 3300 / 4095,
                               mask12 * 3300 / 4095,
                               analogReadMilliVolts(pins[i]));
                    fflush(stdout);
                }
                break;
            }
            case 'x':
            case 'X':
            {
                const int mvA = analogReadMilliVolts(HAL_PIN_MOTOR_SOA);
                const int mvB = analogReadMilliVolts(HAL_PIN_MOTOR_SOB);
                const int mvC = analogReadMilliVolts(HAL_PIN_MOTOR_SOC);
                out.printf("so: A=%dmV B=%dmV C=%dmV | I=%+.3f/%+.3f/%+.3fA\n",
                           mvA,
                           mvB,
                           mvC,
                           (mvA - HAL_MOTOR_CS_OFFSET_MV) / HAL_MOTOR_CS_MV_PER_AMP,
                           (mvB - HAL_MOTOR_CS_OFFSET_MV) / HAL_MOTOR_CS_MV_PER_AMP,
                           (mvC - HAL_MOTOR_CS_OFFSET_MV) / HAL_MOTOR_CS_MV_PER_AMP);
                break;
            }
            case 'b':
            case 'B':
                HAL::EncoderSetPllBandwidth(value);
                out.printf("tune: pll_bw=%.1f rad/s\n", HAL::EncoderPllBandwidth());
                break;
            case 'r':
            case 'R':
                HAL::MotorResetController();
                out.print("tune: reset ok\n");
                break;
            case 'c':
            case 'C':
                HAL::MotorSetTorqueCurrent(value != 0.0f);
                out.printf("tune: foc_current=%d\n", value != 0.0f ? 1 : 0);
                break;
            case 'm':
            case 'M':
            {
                auto& motor = HAL::GetMotorData();
                out.printf("cur: A=%+.3f B=%+.3f C=%+.3f iq=%+.3f id=%+.3f ready=%d foc=%d\n",
                           motor.currentA,
                           motor.currentB,
                           motor.currentC,
                           motor.currentQ,
                           motor.currentD,
                           motor.currentSenseReady ? 1 : 0,
                           motor.torqueCurrent ? 1 : 0);
                break;
            }
            case '?':
            case 'h':
            case 'H':
                out.print("cmds: p<i> i<i> f<lpf> b<pllbw> g<ms> x<so> y<probe> z<sweep> w<bits> k<stress> r<reset> c<cur> m<currdiag> v<rev/s> t<rad/s> e<0|1> q<0|1> d s ?\n");
                break;
            default:
                out.printf("unknown: %s\n", line);
                break;
        }
    }

    void pollSerialTuning()
    {
        static char line[32];
        static uint8_t length = 0;

        while (Serial.available() > 0)
        {
            const char ch = static_cast<char>(Serial.read());
            if (ch == '\r' || ch == '\n')
            {
                if (length == 0)
                {
                    continue;
                }

                line[length] = '\0';
                length = 0;
                handleTuningLine(Serial, line);
            }
            else if (length < sizeof(line) - 1)
            {
                line[length++] = ch;
            }
        }
    }
} // namespace

void EASYPICKER::Setup()
{
    HAL::Inject(new HAL_Board);
}

void EASYPICKER::Loop()
{
    HAL::ImuUpdate();
#if HAL_POWER_POLL
    HAL::PowerPoll();
#endif
    pollCan();
    pollSerialTuning();

    uint32_t now = HAL::Millis();

    if (!motorEnableIssued && now >= kMotorEnableDelayMs)
    {
        motorEnableIssued = true;
        HAL::MotorEnable();
    }

    if (printEnabled)
    {
        if (now - lastEncoderPrintMs >= encoderPrintIntervalMs)
        {
            lastEncoderPrintMs = now;
            printEncoder();
        }

        if (now - lastImuPrintMs >= kImuPrintIntervalMs)
        {
            lastImuPrintMs = now;
            printImu();
        }

        if (now - lastMotorPrintMs >= kMotorPrintIntervalMs)
        {
            lastMotorPrintMs = now;
            printMotor();
        }

        if (now - lastPowerPrintMs >= kPowerPrintIntervalMs)
        {
            lastPowerPrintMs = now;
            printPower();
        }

        if (now - lastCanStatusMs >= kCanStatusIntervalMs)
        {
            lastCanStatusMs = now;
            printCanStatus();
        }
    }

    if (now - lastRgbStepMs >= kRgbStepIntervalMs)
    {
        lastRgbStepMs = now;
        updateRgb();
    }
}
