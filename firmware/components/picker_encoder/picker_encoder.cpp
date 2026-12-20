#include "picker_encoder.h"

#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

namespace picker
{
    namespace encoder
    {
        namespace
        {
            constexpr const char* kTag = "mt6816";
            constexpr uint16_t kReadReg03 = 0x8300;
            constexpr uint16_t kReadReg04 = 0x8400;
            constexpr uint16_t kNoMagnetBit = 0x0002;
            constexpr uint16_t kCpr = 16384;
            constexpr float kTwoPi = 6.28318530718f;
            constexpr int32_t kMaxJumpLsb = 256;
            constexpr uint8_t kMaxJumpStreak = 4;
        }

        Mt6816Sensor::Mt6816Sensor(gpio_num_t sckPin, gpio_num_t misoPin, gpio_num_t mosiPin, gpio_num_t csPin)
            : sck_pin(sckPin), miso_pin(misoPin), mosi_pin(mosiPin), cs_pin(csPin)
        {
        }

        esp_err_t Mt6816Sensor::begin()
        {
            gpio_config_t csConfig = {};
            csConfig.pin_bit_mask = 1ULL << cs_pin;
            csConfig.mode = GPIO_MODE_OUTPUT;
            csConfig.pull_up_en = GPIO_PULLUP_DISABLE;
            csConfig.pull_down_en = GPIO_PULLDOWN_DISABLE;
            csConfig.intr_type = GPIO_INTR_DISABLE;
            ESP_RETURN_ON_ERROR(gpio_config(&csConfig), kTag, "cs gpio");
            gpio_set_level(cs_pin, 1);

            spi_bus_config_t busConfig = {};
            busConfig.mosi_io_num = mosi_pin;
            busConfig.miso_io_num = miso_pin;
            busConfig.sclk_io_num = sck_pin;
            busConfig.quadwp_io_num = -1;
            busConfig.quadhd_io_num = -1;
            busConfig.max_transfer_sz = 4;

            esp_err_t err = spi_bus_initialize(SPI2_HOST, &busConfig, SPI_DMA_DISABLED);
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
            {
                ESP_LOGE(kTag, "spi bus init failed: %s", esp_err_to_name(err));
                return err;
            }

            spi_device_interface_config_t deviceConfig = {};
            deviceConfig.clock_speed_hz = 16000000;
            deviceConfig.mode = 3;
            deviceConfig.spics_io_num = cs_pin;
            deviceConfig.queue_size = 1;
            deviceConfig.flags = SPI_DEVICE_NO_DUMMY;
            // MT6816 is rated to 16 MHz SPI. Without CS setup/hold the first bit after
            // CS assertion is sampled too early and the angle MSB reads back as zero,
            // which shows up as an instant 180 deg jump.
            deviceConfig.cs_ena_pretrans = 8;
            deviceConfig.cs_ena_posttrans = 4;

            err = spi_bus_add_device(SPI2_HOST, &deviceConfig, &device);
            if (err != ESP_OK)
            {
                ESP_LOGE(kTag, "spi add device failed: %s", esp_err_to_name(err));
                return err;
            }

            ESP_LOGI(kTag, "ready on SPI2 host, cs=%d sck=%d miso=%d mosi=%d",
                     static_cast<int>(cs_pin),
                     static_cast<int>(sck_pin),
                     static_cast<int>(miso_pin),
                     static_cast<int>(mosi_pin));
            return ESP_OK;
        }

        bool Mt6816Sensor::transfer16(uint16_t outData, uint16_t& result)
        {
            // The SPI driver sends tx_buffer byte by byte, so the words are split
            // explicitly to keep the MT6816's MSB-first frame order.
            uint8_t txBytes[2] = {static_cast<uint8_t>(outData >> 8), static_cast<uint8_t>(outData & 0xFF)};
            uint8_t rxBytes[2] = {0, 0};

            spi_transaction_t transaction = {};
            transaction.length = 16;
            transaction.tx_buffer = txBytes;
            transaction.rx_buffer = rxBytes;

            result = 0;
            if (spi_device_polling_transmit(device, &transaction) != ESP_OK)
            {
                return false;
            }
            result = static_cast<uint16_t>((static_cast<uint16_t>(rxBytes[0]) << 8) | rxBytes[1]);
            return true;
        }

        bool Mt6816Sensor::parityOk(uint16_t data)
        {
            data ^= data >> 8;
            data ^= data >> 4;
            data ^= data >> 2;
            data ^= data >> 1;
            return (~data) & 1u;
        }

        void Mt6816Sensor::readWords(uint16_t& high, uint16_t& low)
        {
            const bool highOk = transfer16(kReadReg03, high);
            const bool lowOk = transfer16(kReadReg04, low);
            if (!highOk || !lowOk)
            {
                high = 0;
                low = 0;
            }
            last_word_high = high;
            last_word_low = low;
        }

        float Mt6816Sensor::getSensorAngle()
        {
            uint16_t wordHigh = 0;
            uint16_t wordLow = 0;
            readWords(wordHigh, wordLow);
            uint16_t angleData = static_cast<uint16_t>(wordHigh << 8);
            angleData |= wordLow;

            magnet_missing = (angleData & kNoMagnetBit) == kNoMagnetBit;

            last_raw = static_cast<uint16_t>(angleData >> 2);

            if (!parityOk(angleData) || last_raw == 0 || last_raw == (kCpr - 1))
            {
                parity_errors++;
                rejected_frames++;
                return getAngle();
            }

            if (has_valid_raw)
            {
                int32_t delta = static_cast<int32_t>(last_raw) - static_cast<int32_t>(last_valid_raw);
                if (delta > static_cast<int32_t>(kCpr / 2))
                {
                    delta -= kCpr;
                }
                else if (delta < -static_cast<int32_t>(kCpr / 2))
                {
                    delta += kCpr;
                }

                if (delta > kMaxJumpLsb || delta < -kMaxJumpLsb)
                {
                    jump_streak = static_cast<uint8_t>(jump_streak + 1);
                    if (jump_streak < kMaxJumpStreak)
                    {
                        jump_rejects++;
                        rejected_frames++;
                        return getAngle();
                    }
                }
                else
                {
                    jump_streak = 0;
                }
            }

            jump_streak = 0;
            last_valid_raw = last_raw;
            has_valid_raw = true;
            read_calls++;

            return static_cast<float>(last_raw) / static_cast<float>(kCpr) * kTwoPi;
        }

        void Mt6816Sensor::update()
        {
            Sensor::update();
            const int64_t nowUs = esp_timer_get_time();
            const float total = static_cast<float>(full_rotations) * kTwoPi + angle_prev;
            vel_history[vel_head].us = nowUs;
            vel_history[vel_head].angle = total;
            vel_head = (vel_head + 1) % kVelHistory;
            if (vel_count < kVelHistory)
            {
                ++vel_count;
            }
        }

        float Mt6816Sensor::getVelocity()
        {
            if (vel_count < 3)
            {
                return vel_last;
            }
            const int newest = (vel_head + kVelHistory - 1) % kVelHistory;
            const int64_t tNew = vel_history[newest].us;
            const float angleRef = vel_history[newest].angle;
            const float windowSec = static_cast<float>(vel_window_us) * 1e-6f;

            // Least-squares slope over every sample inside the window. The endpoints
            // span one LSB per step, so a two-point difference still carries most of
            // the quantisation noise; the regression averages it out over 15-20
            // samples at the 3.3 kHz FOC rate. Both axes are centred on the newest
            // sample first: subtracting a multi-turn angle near zero avoids losing the
            // small differences to float cancellation in n*sumTA - sumT*sumA.
            float sumT = 0.0f;
            float sumA = 0.0f;
            float sumTT = 0.0f;
            float sumTA = 0.0f;
            int count = 0;
            int index = newest;
            for (int i = 0; i < vel_count; ++i)
            {
                const VelPoint& point = vel_history[index];
                const float t = static_cast<float>(point.us - tNew) * 1e-6f;
                if (-t > windowSec)
                {
                    break;
                }
                const float a = point.angle - angleRef;
                sumT += t;
                sumA += a;
                sumTT += t * t;
                sumTA += t * a;
                ++count;
                index = (index + kVelHistory - 1) % kVelHistory;
            }
            if (count < 2)
            {
                return vel_last;
            }
            const float denom = static_cast<float>(count) * sumTT - sumT * sumT;
            if (denom > 1e-12f)
            {
                vel_last = (static_cast<float>(count) * sumTA - sumT * sumA) / denom;
            }
            return vel_last;
        }
    }
}
