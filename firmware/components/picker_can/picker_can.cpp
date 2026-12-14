#include "picker_can.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "driver/twai.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "picker_gripper.h"

namespace picker
{
    namespace can
    {
        namespace
        {
            constexpr const char* kTag = "picker_can";

            constexpr uint8_t kCmdEnable = 0x01;
            constexpr uint8_t kCmdCalibrate = 0x02;
            constexpr uint8_t kCmdSetCurrent = 0x03;
            constexpr uint8_t kCmdSetVelocity = 0x04;
            constexpr uint8_t kCmdSetPosition = 0x05;
            constexpr uint8_t kCmdSetPositionTime = 0x06;
            constexpr uint8_t kCmdSetPositionLimited = 0x07;
            constexpr uint8_t kCmdSetNodeId = 0x11;
            constexpr uint8_t kCmdSetCurrentLimit = 0x12;
            constexpr uint8_t kCmdRestore = 0x7E;
            constexpr uint8_t kCmdReboot = 0x7F;
            constexpr uint8_t kCmdGetCurrent = 0x21;
            constexpr uint8_t kCmdGetVelocity = 0x22;
            constexpr uint8_t kCmdGetPosition = 0x23;
            constexpr uint8_t kCmdGetOffset = 0x24;
            constexpr uint8_t kCmdGrip = 0x30;
            constexpr uint8_t kCmdRelease = 0x31;
            constexpr uint8_t kCmdHome = 0x32;
            constexpr uint8_t kCmdStatus = 0x33;

            constexpr uint32_t kReplyTimeoutMs = 20;
            constexpr uint32_t kSilenceTimeoutMs = 1000;
            constexpr float kDegreesPerRevolution = 360.0f;

            bool running = false;
            bool busOff = false;
            bool armed = false;
            uint32_t lastRxMs = 0;
            uint8_t nodeId = 7;

            uint32_t nowMs()
            {
                return static_cast<uint32_t>(esp_timer_get_time() / 1000);
            }
            uint32_t rxCount = 0;
            uint32_t txCount = 0;
            uint32_t errorCount = 0;
            uint32_t shortFrameCount = 0;
            uint32_t rejectedBroadcastCount = 0;
            int txPin = -1;
            int rxPin = -1;
            uint32_t bitrateHz = 1000000;

            float decodeFloat(const uint8_t* _data)
            {
                float value = 0.0f;
                memcpy(&value, _data, sizeof(value));
                return value;
            }

            void encodeFloat(float _value, uint8_t* _data)
            {
                memcpy(_data, &_value, sizeof(_value));
            }

            float revolutionsFromAngle(float _angleDeg)
            {
                return _angleDeg / kDegreesPerRevolution;
            }

            bool transmit(uint8_t _cmd, uint8_t* _data, uint8_t _length)
            {
                if (!running)
                {
                    return false;
                }
                if (_data == nullptr || _length > sizeof(twai_message_t::data))
                {
                    return false;
                }
                twai_message_t message = {};
                message.identifier = (static_cast<uint32_t>(nodeId) << 7) | _cmd;
                message.extd = 0;
                message.data_length_code = _length;
                memcpy(message.data, _data, _length);

                if (twai_transmit(&message, pdMS_TO_TICKS(kReplyTimeoutMs)) != ESP_OK)
                {
                    ++errorCount;
                    return false;
                }
                ++txCount;
                return true;
            }

            void replyScalar(uint8_t _cmd, float _value)
            {
                uint8_t payload[8] = {};
                encodeFloat(_value, payload);
                payload[4] = picker::gripper::isBusy() ? 0 : 1;
                transmit(_cmd, payload, 5);
            }

            void handleSetPosition(const uint8_t* _data)
            {
                const float revolutions = decodeFloat(_data);
                const float percent =
                    picker::gripper::openingAtAngle(revolutions * kDegreesPerRevolution);
                if (!std::isfinite(percent))
                {
                    return;
                }

                const picker::gripper::MotionResult result =
                    picker::gripper::moveTo(percent,
                                            picker::gripper::config().defaultForceA,
                                            picker::gripper::config().travelSpeedPercent);
                (void)result;

                if (_data[4])
                {
                    uint8_t payload[8] = {};
                    encodeFloat(revolutionsFromAngle(picker::gripper::motorAngleDeg()), payload);
                    payload[4] = picker::gripper::isBusy() ? 0 : 1;
                    transmit(kCmdGetPosition, payload, 5);
                }
            }

            bool needsPayload(uint8_t _cmd)
            {
                switch (_cmd)
                {
                    case kCmdEnable:
                    case kCmdSetCurrent:
                    case kCmdSetVelocity:
                    case kCmdSetPosition:
                    case kCmdSetPositionTime:
                    case kCmdSetPositionLimited:
                    case kCmdSetNodeId:
                    case kCmdSetCurrentLimit:
                        return true;

                    default:
                        return false;
                }
            }

            bool isBroadcastAllowed(uint8_t _cmd, const uint8_t* _data)
            {
                switch (_cmd)
                {
                    case kCmdGetCurrent:
                    case kCmdGetVelocity:
                    case kCmdGetPosition:
                    case kCmdGetOffset:
                    case kCmdGrip:
                    case kCmdRelease:
                    case kCmdSetPosition:
                    case kCmdSetPositionTime:
                    case kCmdSetPositionLimited:
                        return true;

                    case kCmdEnable:
                    {
                        uint32_t requested = 0;
                        memcpy(&requested, _data, sizeof(requested));
                        return requested == 0u;
                    }

                    default:
                        return false;
                }
            }

            void dispatch(uint8_t _cmd, uint8_t* _data, uint8_t _length)
            {
                if (needsPayload(_cmd) && _length < sizeof(float))
                {
                    ++shortFrameCount;
                    return;
                }
                ++rxCount;

                switch (_cmd)
                {
                    case kCmdEnable:
                    {
                        uint32_t requested = 0;
                        memcpy(&requested, _data, sizeof(requested));
                        if (requested == 1u)
                        {
                            picker::gripper::start();
                        }
                        else
                        {
                            picker::gripper::stop();
                        }
                        break;
                    }
                    case kCmdCalibrate:
                        // Same order as !CAL: without an electrical zero the homing
                        // sweep cannot commutate, so commissioning from a cold bus
                        // has to rebuild the zero first.
                        if (!picker::gripper::isFocReady())
                        {
                            picker::gripper::runFocCalibration();
                        }
                        picker::gripper::calibrate();
                        break;
                    case kCmdSetCurrent:
                        picker::gripper::setParameter("force", fabsf(decodeFloat(_data)));
                        break;
                    case kCmdSetVelocity:
                        break;
                    case kCmdSetPosition:
                    case kCmdSetPositionTime:
                    case kCmdSetPositionLimited:
                        handleSetPosition(_data);
                        break;
                    case kCmdSetNodeId:
                    {
                        uint32_t requested = 0;
                        memcpy(&requested, _data, sizeof(requested));
                        if (requested >= 1 && requested <= 15)
                        {
                            setNodeId(static_cast<uint8_t>(requested));
                            picker::gripper::config().nodeId = static_cast<uint8_t>(requested);
                        }
                        break;
                    }
                    case kCmdSetCurrentLimit:
                        picker::gripper::setParameter("maxcur", fabsf(decodeFloat(_data)));
                        break;
                    case kCmdRestore:
                        picker::gripper::resetConfig();
                        break;
                    case kCmdReboot:
                        esp_restart();
                        break;
                    case kCmdGetCurrent:
                        replyScalar(kCmdGetCurrent, picker::gripper::status().currentA);
                        break;
                    case kCmdGetVelocity:
                        replyScalar(kCmdGetVelocity, picker::gripper::motorVelocityRadS());
                        break;
                    case kCmdGetPosition:
                        replyScalar(kCmdGetPosition, revolutionsFromAngle(picker::gripper::motorAngleDeg()));
                        break;
                    case kCmdGetOffset:
                        replyScalar(kCmdGetOffset, 0.0f);
                        break;
                    case kCmdGrip:
                    {
                        const float force = fabsf(decodeFloat(_data));
                        if (force > 0.0f)
                        {
                            picker::gripper::grip(force);
                        }
                        else
                        {
                            picker::gripper::grip(picker::gripper::config().defaultForceA);
                        }
                        break;
                    }
                    case kCmdRelease:
                        picker::gripper::release();
                        break;
                    case kCmdHome:
                        picker::gripper::calibrate();
                        break;
                    case kCmdStatus:
                        sendStatusEvent();
                        break;
                    default:
                        break;
                }
            }
        }

        bool begin(int _txGpio, int _rxGpio, uint32_t _bitrate, uint8_t _nodeId)
        {
            nodeId = _nodeId;
            txPin = _txGpio;
            rxPin = _rxGpio;
            bitrateHz = _bitrate;

            twai_general_config_t generalConfig = TWAI_GENERAL_CONFIG_DEFAULT(
                static_cast<gpio_num_t>(_txGpio),
                static_cast<gpio_num_t>(_rxGpio),
                TWAI_MODE_NORMAL);
            generalConfig.rx_queue_len = 16;
            generalConfig.tx_queue_len = 8;

            twai_timing_config_t timingConfig = TWAI_TIMING_CONFIG_1MBITS();
            if (_bitrate == 500000)
            {
                timingConfig = TWAI_TIMING_CONFIG_500KBITS();
            }
            else if (_bitrate == 250000)
            {
                timingConfig = TWAI_TIMING_CONFIG_250KBITS();
            }

            twai_filter_config_t filterConfig = TWAI_FILTER_CONFIG_ACCEPT_ALL();

            esp_err_t err = twai_driver_install(&generalConfig, &timingConfig, &filterConfig);
            if (err != ESP_OK)
            {
                ESP_LOGW(kTag, "driver install failed: %s", esp_err_to_name(err));
                running = false;
                return false;
            }

            err = twai_start();
            if (err != ESP_OK)
            {
                ESP_LOGW(kTag, "start failed: %s", esp_err_to_name(err));
                twai_driver_uninstall();
                running = false;
                return false;
            }

            running = true;
            busOff = false;
            armed = false;
            ESP_LOGI(kTag, "twai started: tx=%d rx=%d bitrate=%u node=%u",
                     _txGpio, _rxGpio, static_cast<unsigned>(_bitrate), static_cast<unsigned>(nodeId));
            return true;
        }

        bool restart(uint8_t _nodeId)
        {
            stop();
            if (txPin < 0 || rxPin < 0)
            {
                return false;
            }
            return begin(txPin, rxPin, bitrateHz, _nodeId);
        }

        void stop()
        {
            if (!running)
            {
                return;
            }
            twai_stop();
            twai_driver_uninstall();
            running = false;
            busOff = false;
            armed = false;
        }

        bool isRunning()
        {
            return running;
        }

        void setNodeId(uint8_t _nodeId)
        {
            nodeId = _nodeId;
        }

        void poll()
        {
            if (!running)
            {
                return;
            }

            twai_message_t message = {};
            while (twai_receive(&message, 0) == ESP_OK)
            {
                if (message.extd)
                {
                    continue;
                }
                const uint32_t addressed = message.identifier & 0x780;
                const bool isBroadcast = addressed == 0u;
                if (addressed != (static_cast<uint32_t>(nodeId) << 7) && !isBroadcast)
                {
                    continue;
                }

                const uint8_t command = static_cast<uint8_t>(message.identifier & 0x7F);
                uint8_t data[8] = {};
                memcpy(data, message.data, sizeof(data));

                if (isBroadcast && !isBroadcastAllowed(command, data))
                {
                    ++rejectedBroadcastCount;
                    continue;
                }

                armed = true;
                lastRxMs = nowMs();
                dispatch(command, data, message.data_length_code);
            }

            twai_status_info_t live = {};
            if (twai_get_status_info(&live) == ESP_OK)
            {
                if (live.state == TWAI_STATE_BUS_OFF)
                {
                    busOff = true;
                    ++errorCount;
                    twai_initiate_recovery();
                }
                else
                {
                    busOff = (live.state != TWAI_STATE_RUNNING);
                }
            }
        }

        bool silenceExpired()
        {
            if (!running || !armed)
            {
                return false;
            }
            return nowMs() - lastRxMs >= kSilenceTimeoutMs;
        }

        void disarmSilence()
        {
            armed = false;
        }

        void sendStatusEvent()
        {
            const picker::gripper::Status live = picker::gripper::status();

            uint8_t payload[8] = {};
            payload[0] = static_cast<uint8_t>(live.state);
            payload[1] = static_cast<uint8_t>(live.object);
            payload[2] = static_cast<uint8_t>(live.calibrated ? 1 : 0);
            payload[3] = static_cast<uint8_t>(live.fault);
            payload[4] = static_cast<uint8_t>(live.openingPercent < 0.0f ? 0.0f : live.openingPercent);

            int16_t currentMilliAmp = static_cast<int16_t>(live.currentA * 1000.0f);
            memcpy(&payload[5], &currentMilliAmp, sizeof(currentMilliAmp));
            payload[7] = static_cast<uint8_t>(std::isfinite(live.temperatureC) ? live.temperatureC : 0.0f);

            transmit(kCmdStatus, payload, 8);
        }

        Info info()
        {
            Info result = {};
            result.running = running;
            result.busOff = busOff;
            result.rxCount = rxCount;
            result.txCount = txCount;
            result.errorCount = errorCount;
            result.rejectedBroadcastCount = rejectedBroadcastCount;
            result.shortFrameCount = shortFrameCount;
            result.nodeId = nodeId;
            return result;
        }

        size_t formatInfo(char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }
            const int written = snprintf(_buffer, _size,
                                         "can run=%d busoff=%d node=%u rx=%u tx=%u err=%u rej=%u short=%u",
                                         running ? 1 : 0,
                                         busOff ? 1 : 0,
                                         static_cast<unsigned>(nodeId),
                                         static_cast<unsigned>(rxCount),
                                         static_cast<unsigned>(txCount),
                                         static_cast<unsigned>(errorCount),
                                         static_cast<unsigned>(rejectedBroadcastCount),
                                         static_cast<unsigned>(shortFrameCount));
            if (written < 0)
            {
                return 0;
            }
            return (static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : _size - 1;
        }
    }
}
