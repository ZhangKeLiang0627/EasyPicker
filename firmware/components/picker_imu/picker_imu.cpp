#include "picker_imu.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace picker
{
    namespace imu
    {
        namespace
        {
            constexpr const char* kTag = "picker_imu";

            constexpr uint8_t kRegWhoAmI = 0x00;
            constexpr uint8_t kRegCtrl1 = 0x02;
            constexpr uint8_t kRegCtrl2 = 0x03;
            constexpr uint8_t kRegCtrl3 = 0x04;
            constexpr uint8_t kRegCtrl5 = 0x06;
            constexpr uint8_t kRegCtrl7 = 0x08;
            constexpr uint8_t kRegStatus0 = 0x2D;
            constexpr uint8_t kRegTempL = 0x33;
            constexpr uint8_t kRegAccelXl = 0x35;

            constexpr uint8_t kWhoAmIValue = 0x05;
            constexpr uint8_t kAddressLow = 0x6A;
            constexpr uint8_t kAddressHigh = 0x6B;

            constexpr float kAccelLsbPerG = 1024.0f;
            constexpr float kGyroLsbPerDps = 32.768f;
            constexpr float kYawDeadbandDps = 0.6f;
            constexpr float kTapThresholdG = 1.2f;
            constexpr float kTapRestoreG = 0.4f;

            i2c_master_bus_handle_t bus = nullptr;
            i2c_master_dev_handle_t device = nullptr;
            bool present = false;
            uint8_t detectedId = 0;

            Sample state = {};
            bool tapLatched = false;
            uint32_t lastPollUs = 0;
            uint32_t tapHoldUntilMs = 0;

            esp_err_t writeRegister(uint8_t _reg, uint8_t _value)
            {
                const uint8_t payload[2] = {_reg, _value};
                return i2c_master_transmit(device, payload, sizeof(payload), 50);
            }

            esp_err_t readRegisters(uint8_t _reg, uint8_t* _buffer, size_t _length)
            {
                return i2c_master_transmit_receive(device, &_reg, 1, _buffer, _length, 50);
            }

            int16_t decodeWord(const uint8_t* _buffer, size_t _offset)
            {
                return static_cast<int16_t>(static_cast<uint16_t>(_buffer[_offset]) |
                                            (static_cast<uint16_t>(_buffer[_offset + 1]) << 8));
            }

            bool openBus(int _sda, int _scl)
            {
                i2c_master_bus_config_t busConfig = {};
                busConfig.i2c_port = I2C_NUM_0;
                busConfig.sda_io_num = static_cast<gpio_num_t>(_sda);
                busConfig.scl_io_num = static_cast<gpio_num_t>(_scl);
                busConfig.clk_source = I2C_CLK_SRC_DEFAULT;
                busConfig.glitch_ignore_cnt = 7;
                busConfig.flags.enable_internal_pullup = true;

                const esp_err_t err = i2c_new_master_bus(&busConfig, &bus);
                if (err != ESP_OK)
                {
                    ESP_LOGW(kTag, "bus init failed on sda=%d scl=%d: %s", _sda, _scl, esp_err_to_name(err));
                    bus = nullptr;
                    return false;
                }
                return true;
            }

            void closeBus()
            {
                if (device != nullptr)
                {
                    i2c_master_bus_rm_device(device);
                    device = nullptr;
                }
                if (bus != nullptr)
                {
                    i2c_del_master_bus(bus);
                    bus = nullptr;
                }
            }

            bool probeAddress(uint8_t _address)
            {
                if (bus == nullptr)
                {
                    return false;
                }
                if (i2c_master_probe(bus, _address, 50) != ESP_OK)
                {
                    return false;
                }

                i2c_device_config_t deviceConfig = {};
                deviceConfig.dev_addr_length = I2C_ADDR_BIT_LEN_7;
                deviceConfig.device_address = _address;
                deviceConfig.scl_speed_hz = 400000;
                if (i2c_master_bus_add_device(bus, &deviceConfig, &device) != ESP_OK)
                {
                    device = nullptr;
                    return false;
                }

                uint8_t id = 0;
                if (readRegisters(kRegWhoAmI, &id, 1) != ESP_OK)
                {
                    i2c_master_bus_rm_device(device);
                    device = nullptr;
                    return false;
                }
                detectedId = id;
                return id == kWhoAmIValue;
            }

            bool configure()
            {
                if (writeRegister(kRegCtrl1, 0x40) != ESP_OK)
                {
                    return false;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
                if (writeRegister(kRegCtrl2, 0x62) != ESP_OK)
                {
                    return false;
                }
                if (writeRegister(kRegCtrl3, 0x66) != ESP_OK)
                {
                    return false;
                }
                if (writeRegister(kRegCtrl5, 0x73) != ESP_OK)
                {
                    return false;
                }
                vTaskDelay(pdMS_TO_TICKS(10));
                if (writeRegister(kRegCtrl7, 0x03) != ESP_OK)
                {
                    return false;
                }
                vTaskDelay(pdMS_TO_TICKS(60));
                return true;
            }
        }

        bool begin(int _sda, int _scl)
        {
            present = false;
            device = nullptr;
            bus = nullptr;

            const int sdaCandidates[2] = {_sda, _scl};
            const int sclCandidates[2] = {_scl, _sda};
            const uint8_t addresses[2] = {kAddressLow, kAddressHigh};

            for (int layout = 0; layout < 2 && !present; ++layout)
            {
                if (!openBus(sdaCandidates[layout], sclCandidates[layout]))
                {
                    continue;
                }
                for (uint8_t address : addresses)
                {
                    if (probeAddress(address))
                    {
                        if (configure())
                        {
                            present = true;
                            ESP_LOGI(kTag, "qmi8658 at 0x%02X, sda=%d scl=%d",
                                     address, sdaCandidates[layout], sclCandidates[layout]);
                        }
                        break;
                    }
                }
                if (!present)
                {
                    closeBus();
                }
            }

            if (!present)
            {
                ESP_LOGW(kTag, "no qmi8658 found on either sda/scl layout");
                return false;
            }

            state = {};
            tapLatched = false;
            lastPollUs = static_cast<uint32_t>(esp_timer_get_time());
            return true;
        }

        bool isPresent()
        {
            return present;
        }

        uint8_t chipId()
        {
            return detectedId;
        }

        void poll()
        {
            if (!present || device == nullptr)
            {
                return;
            }

            const uint32_t nowUs = static_cast<uint32_t>(esp_timer_get_time());
            float dt = static_cast<float>(nowUs - lastPollUs) / 1000000.0f;
            lastPollUs = nowUs;
            if (dt <= 0.0f || dt > 0.2f)
            {
                dt = 0.02f;
            }

            uint8_t status = 0;
            if (readRegisters(kRegStatus0, &status, 1) != ESP_OK)
            {
                return;
            }

            uint8_t raw[12] = {};
            if (readRegisters(kRegAccelXl, raw, sizeof(raw)) != ESP_OK)
            {
                return;
            }

            const float accelX = static_cast<float>(decodeWord(raw, 0)) / kAccelLsbPerG;
            const float accelY = static_cast<float>(decodeWord(raw, 2)) / kAccelLsbPerG;
            const float accelZ = static_cast<float>(decodeWord(raw, 4)) / kAccelLsbPerG;
            const float gyroX = static_cast<float>(decodeWord(raw, 6)) / kGyroLsbPerDps;
            const float gyroY = static_cast<float>(decodeWord(raw, 8)) / kGyroLsbPerDps;
            const float gyroZ = static_cast<float>(decodeWord(raw, 10)) / kGyroLsbPerDps;

            state.accelG[0] = accelX;
            state.accelG[1] = accelY;
            state.accelG[2] = accelZ;
            state.gyroDps[0] = gyroX;
            state.gyroDps[1] = gyroY;
            state.gyroDps[2] = gyroZ;
            state.rollDeg = atan2f(accelY, accelZ) * 57.2957795f;
            state.pitchDeg = atan2f(-accelX, sqrtf(accelY * accelY + accelZ * accelZ)) * 57.2957795f;

            if (fabsf(gyroZ) > kYawDeadbandDps)
            {
                state.yawDeg += gyroZ * dt;
            }

            uint8_t temperatureRaw[2] = {};
            if (readRegisters(kRegTempL, temperatureRaw, sizeof(temperatureRaw)) == ESP_OK)
            {
                const int16_t rawTemp = decodeWord(temperatureRaw, 0);
                state.temperatureC = static_cast<float>(rawTemp) / 256.0f;
            }

            state.valid = true;

            const float magnitude = sqrtf(accelX * accelX + accelY * accelY + accelZ * accelZ);
            const uint32_t nowMs = nowUs / 1000;
            if (magnitude > kTapThresholdG)
            {
                tapHoldUntilMs = nowMs + 120;
            }
            tapLatched = (nowMs < tapHoldUntilMs) && (magnitude > kTapRestoreG);
        }

        Sample sample()
        {
            return state;
        }

        bool tapped()
        {
            const bool latched = tapLatched;
            tapLatched = false;
            return latched;
        }

        size_t formatRegisters(char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0 || !present || device == nullptr)
            {
                return 0;
            }

            uint8_t regs[7] = {};
            for (uint8_t i = 0; i < 7; ++i)
            {
                if (readRegisters(static_cast<uint8_t>(kRegCtrl1 + i), &regs[i], 1) != ESP_OK)
                {
                    regs[i] = 0xEE;
                }
            }

            uint8_t status = 0;
            readRegisters(kRegStatus0, &status, 1);

            uint8_t raw[12] = {};
            readRegisters(kRegAccelXl, raw, sizeof(raw));

            const int written = snprintf(_buffer,
                                         _size,
                                         "ctrl1=%02X ctrl2=%02X ctrl3=%02X ctrl4=%02X ctrl5=%02X ctrl6=%02X ctrl7=%02X st=%02X raw=%d,%d,%d,%d,%d,%d",
                                         regs[0], regs[1], regs[2], regs[3], regs[4], regs[5], regs[6], status,
                                         static_cast<int>(decodeWord(raw, 0)),
                                         static_cast<int>(decodeWord(raw, 2)),
                                         static_cast<int>(decodeWord(raw, 4)),
                                         static_cast<int>(decodeWord(raw, 6)),
                                         static_cast<int>(decodeWord(raw, 8)),
                                         static_cast<int>(decodeWord(raw, 10)));
            if (written < 0)
            {
                return 0;
            }
            return (static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : _size - 1;
        }

        size_t formatInfo(char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }

            if (!present)
            {
                const int written = snprintf(_buffer, _size, "imu=absent");
                return (written > 0 && static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : 0;
            }

            const int written = snprintf(_buffer,
                                         _size,
                                         "imu=0x%02X a=%.2f,%.2f,%.2f g=%.1f,%.1f,%.1f rp=%.1f,%.1f yaw=%.1f t=%.1f",
                                         detectedId,
                                         static_cast<double>(state.accelG[0]),
                                         static_cast<double>(state.accelG[1]),
                                         static_cast<double>(state.accelG[2]),
                                         static_cast<double>(state.gyroDps[0]),
                                         static_cast<double>(state.gyroDps[1]),
                                         static_cast<double>(state.gyroDps[2]),
                                         static_cast<double>(state.rollDeg),
                                         static_cast<double>(state.pitchDeg),
                                         static_cast<double>(state.yawDeg),
                                         static_cast<double>(state.temperatureC));
            if (written < 0)
            {
                return 0;
            }
            return (static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : _size - 1;
        }
    }
}
