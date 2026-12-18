#include "picker_imu.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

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
            constexpr float kTapThresholdG = 1.2f;
            constexpr float kTapRestoreG = 0.4f;
            constexpr float kDegPerRad = 57.2957795f;
            constexpr float kRadPerDeg = 0.0174532925f;
            constexpr float kMahonyKp = 1.0f;
            constexpr float kMahonyKi = 0.05f;
            constexpr float kBiasWindowUs = 1000000.0f;
            constexpr float kBiasMaxGyroDps = 10.0f;
            constexpr float kBiasGravityTolG = 0.06f;
            constexpr uint32_t kBiasMinSamples = 50;
            constexpr uint8_t kBiasMaxAttempts = 3;
            constexpr uint32_t kQuietWindowUs = 2000000;
            constexpr float kQuietGravityTolG = 0.03f;
            constexpr float kQuietGyroTolDps = 1.5f;
            constexpr float kBiasBlendGain = 0.25f;
            constexpr float kBiasSaveDeltaDps = 0.3f;
            constexpr const char* kNvsNamespace = "picker_imu";
            constexpr const char* kNvsBiasKey = "gyroBias";
            constexpr const size_t kBiasBlobBytes = 3 * sizeof(float);

            const float kAxisMap[3][3] = {
                {1.0f, 0.0f, 0.0f},
                {0.0f, 1.0f, 0.0f},
                {0.0f, 0.0f, 1.0f},
            };

            i2c_master_bus_handle_t bus = nullptr;
            i2c_master_dev_handle_t device = nullptr;
            bool present = false;
            uint8_t detectedId = 0;

            Sample state = {};
            bool tapLatched = false;
            uint32_t lastPollUs = 0;
            uint32_t tapHoldUntilMs = 0;

            float quatW = 1.0f;
            float quatX = 0.0f;
            float quatY = 0.0f;
            float quatZ = 0.0f;
            float integralX = 0.0f;
            float integralY = 0.0f;
            float integralZ = 0.0f;

            float gyroBiasDps[3] = {};
            float savedBiasDps[3] = {};
            bool biasReady = false;
            bool biasCapturing = false;
            bool biasCapturePending = true;
            bool alignPending = true;
            uint32_t biasCaptureStartUs = 0;
            uint32_t biasCaptureCount = 0;
            float biasCaptureSum[3] = {};
            uint8_t biasCaptureAttempts = 0;

            bool quietActive = false;
            uint32_t quietStartUs = 0;
            uint32_t quietCount = 0;
            float quietSum[3] = {};

            void resetFilter()
            {
                quatW = 1.0f;
                quatX = 0.0f;
                quatY = 0.0f;
                quatZ = 0.0f;
                integralX = 0.0f;
                integralY = 0.0f;
                integralZ = 0.0f;
                quietActive = false;
                quietCount = 0;
                quietSum[0] = 0.0f;
                quietSum[1] = 0.0f;
                quietSum[2] = 0.0f;
            }

            void loadBias()
            {
                biasReady = false;
                savedBiasDps[0] = 0.0f;
                savedBiasDps[1] = 0.0f;
                savedBiasDps[2] = 0.0f;
                gyroBiasDps[0] = 0.0f;
                gyroBiasDps[1] = 0.0f;
                gyroBiasDps[2] = 0.0f;
                nvs_handle_t handle = 0;
                if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK)
                {
                    return;
                }
                float stored[3] = {};
                size_t length = sizeof(stored);
                const esp_err_t err = nvs_get_blob(handle, kNvsBiasKey, stored, &length);
                nvs_close(handle);
                if (err != ESP_OK || length != kBiasBlobBytes)
                {
                    return;
                }
                for (int axis = 0; axis < 3; ++axis)
                {
                    gyroBiasDps[axis] = stored[axis];
                    savedBiasDps[axis] = stored[axis];
                }
                biasReady = true;
            }

            void saveBias()
            {
                nvs_handle_t handle = 0;
                if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK)
                {
                    return;
                }
                const esp_err_t written = nvs_set_blob(handle, kNvsBiasKey, gyroBiasDps, kBiasBlobBytes);
                if (written == ESP_OK)
                {
                    nvs_commit(handle);
                    for (int axis = 0; axis < 3; ++axis)
                    {
                        savedBiasDps[axis] = gyroBiasDps[axis];
                    }
                }
                nvs_close(handle);
            }

            void alignToGravity(const float* _accel)
            {
                const float halfRoll = 0.5f * atan2f(_accel[1], _accel[2]);
                const float halfPitch = 0.5f * atan2f(-_accel[0], sqrtf(_accel[1] * _accel[1] + _accel[2] * _accel[2]));
                const float sinRoll = sinf(halfRoll);
                const float cosRoll = cosf(halfRoll);
                const float sinPitch = sinf(halfPitch);
                const float cosPitch = cosf(halfPitch);
                quatW = cosRoll * cosPitch;
                quatX = sinRoll * cosPitch;
                quatY = cosRoll * sinPitch;
                quatZ = -sinRoll * sinPitch;
                integralX = 0.0f;
                integralY = 0.0f;
                integralZ = 0.0f;
                alignPending = false;
            }

            void startBiasCapture(uint32_t _nowUs)
            {
                biasCapturing = true;
                biasCaptureStartUs = _nowUs;
                biasCaptureCount = 0;
                biasCaptureSum[0] = 0.0f;
                biasCaptureSum[1] = 0.0f;
                biasCaptureSum[2] = 0.0f;
            }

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
            resetFilter();
            alignPending = true;
            loadBias();
            biasCaptureAttempts = 0;
            biasCapturing = false;
            biasCapturePending = true;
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

            const float rawAccel[3] = {
                static_cast<float>(decodeWord(raw, 0)) / kAccelLsbPerG,
                static_cast<float>(decodeWord(raw, 2)) / kAccelLsbPerG,
                static_cast<float>(decodeWord(raw, 4)) / kAccelLsbPerG,
            };
            const float rawGyro[3] = {
                static_cast<float>(decodeWord(raw, 6)) / kGyroLsbPerDps,
                static_cast<float>(decodeWord(raw, 8)) / kGyroLsbPerDps,
                static_cast<float>(decodeWord(raw, 10)) / kGyroLsbPerDps,
            };
            float accel[3] = {};
            float gyro[3] = {};
            for (int axis = 0; axis < 3; ++axis)
            {
                accel[axis] = kAxisMap[axis][0] * rawAccel[0] + kAxisMap[axis][1] * rawAccel[1] +
                              kAxisMap[axis][2] * rawAccel[2];
                gyro[axis] = kAxisMap[axis][0] * rawGyro[0] + kAxisMap[axis][1] * rawGyro[1] +
                             kAxisMap[axis][2] * rawGyro[2];
            }
            state.accelG[0] = accel[0];
            state.accelG[1] = accel[1];
            state.accelG[2] = accel[2];
            state.gyroDps[0] = gyro[0];
            state.gyroDps[1] = gyro[1];
            state.gyroDps[2] = gyro[2];

            const float accelNorm = sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);

            if (alignPending && accelNorm > 0.1f)
            {
                alignToGravity(accel);
            }

            if (biasCapturePending)
            {
                biasCapturePending = false;
                biasCaptureAttempts = 0;
                startBiasCapture(nowUs);
            }

            if (biasCapturing)
            {
                const bool steady = fabsf(accelNorm - 1.0f) < kBiasGravityTolG &&
                                    fabsf(gyro[0]) < kBiasMaxGyroDps &&
                                    fabsf(gyro[1]) < kBiasMaxGyroDps &&
                                    fabsf(gyro[2]) < kBiasMaxGyroDps;
                if (steady)
                {
                    biasCaptureSum[0] += gyro[0];
                    biasCaptureSum[1] += gyro[1];
                    biasCaptureSum[2] += gyro[2];
                    ++biasCaptureCount;
                }
                if (static_cast<float>(nowUs - biasCaptureStartUs) >= kBiasWindowUs)
                {
                    if (biasCaptureCount >= kBiasMinSamples)
                    {
                        for (int axis = 0; axis < 3; ++axis)
                        {
                            gyroBiasDps[axis] = biasCaptureSum[axis] / static_cast<float>(biasCaptureCount);
                        }
                        biasReady = true;
                        biasCapturing = false;
                        saveBias();
                        ESP_LOGI(kTag, "gyro bias %.2f,%.2f,%.2f dps from %u samples",
                                 static_cast<double>(gyroBiasDps[0]),
                                 static_cast<double>(gyroBiasDps[1]),
                                 static_cast<double>(gyroBiasDps[2]),
                                 static_cast<unsigned>(biasCaptureCount));
                    }
                    else if (static_cast<uint8_t>(biasCaptureAttempts + 1) >= kBiasMaxAttempts)
                    {
                        biasCapturing = false;
                        ESP_LOGW(kTag, "gyro bias capture skipped, using %s",
                                 biasReady ? "stored bias" : "zero bias");
                    }
                    else
                    {
                        ++biasCaptureAttempts;
                        startBiasCapture(nowUs);
                    }
                }
            }

            const float correctedGyro[3] = {
                (gyro[0] - (biasReady ? gyroBiasDps[0] : 0.0f)) * kRadPerDeg,
                (gyro[1] - (biasReady ? gyroBiasDps[1] : 0.0f)) * kRadPerDeg,
                (gyro[2] - (biasReady ? gyroBiasDps[2] : 0.0f)) * kRadPerDeg,
            };

            float accelUnit[3] = {0.0f, 0.0f, 1.0f};
            if (accelNorm > 0.1f)
            {
                accelUnit[0] = accel[0] / accelNorm;
                accelUnit[1] = accel[1] / accelNorm;
                accelUnit[2] = accel[2] / accelNorm;
            }
            const float gravityX = 2.0f * (quatX * quatZ - quatW * quatY);
            const float gravityY = 2.0f * (quatW * quatX + quatY * quatZ);
            const float gravityZ = quatW * quatW - quatX * quatX - quatY * quatY + quatZ * quatZ;
            const float errorX = accelUnit[1] * gravityZ - accelUnit[2] * gravityY;
            const float errorY = accelUnit[2] * gravityX - accelUnit[0] * gravityZ;
            const float errorZ = accelUnit[0] * gravityY - accelUnit[1] * gravityX;
            integralX += kMahonyKi * errorX * dt;
            integralY += kMahonyKi * errorY * dt;
            integralZ += kMahonyKi * errorZ * dt;

            const float rateX = correctedGyro[0] + kMahonyKp * errorX + integralX;
            const float rateY = correctedGyro[1] + kMahonyKp * errorY + integralY;
            const float rateZ = correctedGyro[2] + kMahonyKp * errorZ + integralZ;

            const float halfDt = 0.5f * dt;
            const float nextW = quatW + (-quatX * rateX - quatY * rateY - quatZ * rateZ) * halfDt;
            const float nextX = quatX + (quatW * rateX + quatY * rateZ - quatZ * rateY) * halfDt;
            const float nextY = quatY + (quatW * rateY - quatX * rateZ + quatZ * rateX) * halfDt;
            const float nextZ = quatZ + (quatW * rateZ + quatX * rateY - quatY * rateX) * halfDt;
            const float quatNorm = sqrtf(nextW * nextW + nextX * nextX + nextY * nextY + nextZ * nextZ);
            if (quatNorm > 0.0001f)
            {
                quatW = nextW / quatNorm;
                quatX = nextX / quatNorm;
                quatY = nextY / quatNorm;
                quatZ = nextZ / quatNorm;
            }

            state.rollDeg = atan2f(2.0f * (quatW * quatX + quatY * quatZ),
                                   1.0f - 2.0f * (quatX * quatX + quatY * quatY)) * kDegPerRad;
            float pitchSine = 2.0f * (quatW * quatY - quatZ * quatX);
            if (pitchSine > 1.0f)
            {
                pitchSine = 1.0f;
            }
            else if (pitchSine < -1.0f)
            {
                pitchSine = -1.0f;
            }
            state.pitchDeg = asinf(pitchSine) * kDegPerRad;
            state.yawDeg = atan2f(2.0f * (quatW * quatZ + quatX * quatY),
                                  1.0f - 2.0f * (quatY * quatY + quatZ * quatZ)) * kDegPerRad;

            if (biasReady && !biasCapturing)
            {
                const bool still = fabsf(accelNorm - 1.0f) < kQuietGravityTolG &&
                                   fabsf(gyro[0] - gyroBiasDps[0]) < kQuietGyroTolDps &&
                                   fabsf(gyro[1] - gyroBiasDps[1]) < kQuietGyroTolDps &&
                                   fabsf(gyro[2] - gyroBiasDps[2]) < kQuietGyroTolDps;
                if (still)
                {
                    if (!quietActive)
                    {
                        quietActive = true;
                        quietStartUs = nowUs;
                        quietCount = 0;
                        quietSum[0] = 0.0f;
                        quietSum[1] = 0.0f;
                        quietSum[2] = 0.0f;
                    }
                    quietSum[0] += gyro[0];
                    quietSum[1] += gyro[1];
                    quietSum[2] += gyro[2];
                    ++quietCount;
                    if (nowUs - quietStartUs >= kQuietWindowUs && quietCount >= 100)
                    {
                        for (int axis = 0; axis < 3; ++axis)
                        {
                            const float mean = quietSum[axis] / static_cast<float>(quietCount);
                            gyroBiasDps[axis] += kBiasBlendGain * (mean - gyroBiasDps[axis]);
                        }
                        if (fabsf(gyroBiasDps[0] - savedBiasDps[0]) > kBiasSaveDeltaDps ||
                            fabsf(gyroBiasDps[1] - savedBiasDps[1]) > kBiasSaveDeltaDps ||
                            fabsf(gyroBiasDps[2] - savedBiasDps[2]) > kBiasSaveDeltaDps)
                        {
                            saveBias();
                        }
                        quietActive = false;
                        quietCount = 0;
                    }
                }
                else
                {
                    quietActive = false;
                    quietCount = 0;
                }
            }

            uint8_t temperatureRaw[2] = {};
            if (readRegisters(kRegTempL, temperatureRaw, sizeof(temperatureRaw)) == ESP_OK)
            {
                const int16_t rawTemp = decodeWord(temperatureRaw, 0);
                state.temperatureC = static_cast<float>(rawTemp) / 256.0f;
            }

            state.valid = true;

            const uint32_t nowMs = nowUs / 1000;
            if (accelNorm > kTapThresholdG)
            {
                tapHoldUntilMs = nowMs + 120;
            }
            tapLatched = (nowMs < tapHoldUntilMs) && (accelNorm > kTapRestoreG);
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
