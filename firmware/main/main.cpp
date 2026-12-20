#include <cmath>
#include <cstdio>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#include "esp_simplefoc.h"
#include "nvs_flash.h"

#include "picker_motor.h"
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

    void pickerUartSink(const char* _line)
    {
        printf("%s\n", _line);
    }

    void pickerRespond(const char* _line)
    {
        picker::link::respond(_line);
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

    if (!picker::motor::begin())
    {
        return;
    }
    picker::led::setMode(picker::led::Mode::check);

    picker::gripper::BoardHooks pickerHooks = {};
    picker::motor::fillHooks(pickerHooks);
    picker::gripper::begin(pickerHooks);
    picker::gripper::setAlignmentReady(picker::motor::isFocRestored());
    picker::link::registerChannel(picker::link::Source::uart, pickerUartSink);
    picker::link::registerChannel(picker::link::Source::ble, pickerBleSink);
    if (!picker::link::begin(picker::proto::execute, picker::motor::handleDebugLine))
    {
        ESP_LOGW(kTag, "command queue unavailable");
    }
    picker::proto::begin(pickerRespond);

    // initFOC() leaves the bridge enabled with target 0 in velocity mode. The rack
    // spring back-drives the pinion, the velocity integrator winds up to the current
    // limit and both jaws clamp at that current right after boot. Park the bridge at
    // the configured cap instead; nothing conducts until the gripper starts.
    picker::motor::park();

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

    if (!picker::motor::startTask())
    {
        ESP_LOGE(kTag, "foc task unavailable");
    }
    xTaskCreatePinnedToCore(uartTask, "uart", 4096, nullptr, 5, nullptr, 0);
    xTaskCreatePinnedToCore(pickerTask, "picker", 3072, nullptr, 4, nullptr, 0);

    ESP_LOGI(kTag, "ready, type h for commands");
}
