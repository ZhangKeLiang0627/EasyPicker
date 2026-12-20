#pragma once

#include <cstdint>

#include "esp_err.h"
#include "hal/gpio_types.h"
#include "driver/spi_master.h"
#include "common/base_classes/Sensor.h"

// MT6816 14-bit magnetic encoder, SPI mode 3. Two 16-bit frames read the
// high and low halves of the angle register; each frame carries a parity bit.
namespace picker
{
    namespace encoder
    {
        class Mt6816Sensor : public Sensor
        {
        public:
            Mt6816Sensor(gpio_num_t sckPin, gpio_num_t misoPin, gpio_num_t mosiPin, gpio_num_t csPin);

            esp_err_t begin();

            float getSensorAngle() override;

            // Velocity is estimated over a sliding time window instead of the base
            // class's single-sample difference. At 3.3 kHz a 14-bit encoder moves by
            // about 1.1 rad/s per LSB, so the one-step difference is all quantisation
            // noise and the velocity loop cannot use gain without exciting a
            // 30-45 Hz limit cycle. A least-squares slope over ~6 ms keeps the noise
            // down while costing only half the window in delay.
            float getVelocity() override;
            void update() override;

            bool magnetMissing() const { return magnet_missing; }
            uint32_t parityErrors() const { return parity_errors; }
            uint32_t readCalls() const { return read_calls; }
            uint32_t rejectedFrames() const { return rejected_frames; }
            uint32_t jumpRejects() const { return jump_rejects; }
            uint16_t lastRaw() const { return last_raw; }
            uint16_t lastWordHigh() const { return last_word_high; }
            uint16_t lastWordLow() const { return last_word_low; }
            void readWords(uint16_t& high, uint16_t& low);

        private:
            bool transfer16(uint16_t outData, uint16_t& result);
            static bool parityOk(uint16_t data);

            gpio_num_t sck_pin;
            gpio_num_t miso_pin;
            gpio_num_t mosi_pin;
            gpio_num_t cs_pin;

            spi_device_handle_t device = nullptr;

            bool magnet_missing = false;
            uint32_t parity_errors = 0;
            uint32_t read_calls = 0;
            uint32_t rejected_frames = 0;
            uint32_t jump_rejects = 0;
            uint16_t last_raw = 0;
            uint16_t last_word_high = 0;
            uint16_t last_word_low = 0;
            uint16_t last_valid_raw = 0;
            bool has_valid_raw = false;
            uint8_t jump_streak = 0;

            static constexpr int kVelHistory = 48;
            struct VelPoint
            {
                int64_t us;
                float angle;
            };
            VelPoint vel_history[kVelHistory];
            int vel_head = 0;
            int vel_count = 0;
            int64_t vel_window_us = 6000;
            float vel_last = 0.0f;
        };
    }
}
