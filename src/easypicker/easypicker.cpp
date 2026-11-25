#include "easypicker.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include "hal/hal.h"
#include "hal/hal_board/hal_board.h"
#include "hal/hal_board/hal_config.h"

namespace
{
    constexpr uint32_t kImuPrintIntervalMs = 200;
    constexpr uint32_t kEncoderPrintIntervalMs = 200;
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

        printf("motor: enabled=%d mode=%d target=%.2f rad/s | vq=%.2f vd=%.2f\n",
               motor.enabled ? 1 : 0,
               static_cast<int>(motor.mode),
               motor.target,
               motor.voltageQ,
               motor.voltageD);
    }

    void printEncoder()
    {
        auto& enc = HAL::GetEncoderData();
        if (!enc.installed)
        {
            printf("enc: not initialized\n");
            return;
        }

        printf("enc: raw=%5u/16383 deg=%7.2f vel=%+7.3f rev/s magnet=%d spread=%2u zero=%lu reads=%lu\n",
               enc.rawAngle,
               enc.angleDeg,
               enc.velocityRevPerSec,
               enc.magnetDetected ? 1 : 0,
               enc.rawSpread,
               (unsigned long)enc.zeroReadCount,
               (unsigned long)enc.readCount);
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
} // namespace

void EASYPICKER::Setup()
{
    HAL::Inject(new HAL_Board);
}

void EASYPICKER::Loop()
{
    HAL::ImuUpdate();
    HAL::MotorUpdate();
    HAL::EncoderUpdate();
    pollCan();

    uint32_t now = HAL::Millis();

    if (!motorEnableIssued && now >= kMotorEnableDelayMs)
    {
        motorEnableIssued = true;
        HAL::MotorEnable();
    }

    if (now - lastEncoderPrintMs >= kEncoderPrintIntervalMs)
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
        HAL::PowerUpdate();
        printPower();
    }

    if (now - lastRgbStepMs >= kRgbStepIntervalMs)
    {
        lastRgbStepMs = now;
        updateRgb();
    }

    if (now - lastCanStatusMs >= kCanStatusIntervalMs)
    {
        lastCanStatusMs = now;
        printCanStatus();
    }
}
