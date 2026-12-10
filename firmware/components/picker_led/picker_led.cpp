#include "picker_led.h"

#include <cstdio>

#include "esp_log.h"
#include "led_strip.h"

namespace picker
{
    namespace led
    {
        namespace
        {
            constexpr const char* kTag = "picker_led";
            constexpr uint16_t kMaxLeds = 64;
            constexpr float kChannelBudget = 0.75f * 255.0f;

            led_strip_handle_t strip = nullptr;
            uint16_t ledCount = 0;
            uint8_t brightness = 80;
            Mode currentMode = Mode::boot;
            float progress = 0.0f;
            bool manual = false;
            uint8_t manualRed = 0;
            uint8_t manualGreen = 0;
            uint8_t manualBlue = 0;
            uint32_t phase = 0;
            uint32_t lastPaintMs = 0;
            uint8_t frameRed[kMaxLeds] = {};
            uint8_t frameGreen[kMaxLeds] = {};
            uint8_t frameBlue[kMaxLeds] = {};

            void setPixel(uint16_t _index, uint8_t _red, uint8_t _green, uint8_t _blue)
            {
                if (_index >= kMaxLeds)
                {
                    return;
                }
                frameRed[_index] = _red;
                frameGreen[_index] = _green;
                frameBlue[_index] = _blue;
            }

            void scaleFrame()
            {
                const float brightScale = static_cast<float>(brightness) / 100.0f;
                uint32_t total = 0;
                for (uint16_t i = 0; i < ledCount; ++i)
                {
                    total += frameRed[i];
                    total += frameGreen[i];
                    total += frameBlue[i];
                }

                const float budget = kChannelBudget * ledCount / 24.0f;
                float powerScale = 1.0f;
                if (total > 0 && static_cast<float>(total) * brightScale > budget)
                {
                    powerScale = budget / (static_cast<float>(total) * brightScale);
                }

                const float finalScale = brightScale * powerScale;
                for (uint16_t i = 0; i < ledCount; ++i)
                {
                    frameRed[i] = static_cast<uint8_t>(static_cast<float>(frameRed[i]) * finalScale);
                    frameGreen[i] = static_cast<uint8_t>(static_cast<float>(frameGreen[i]) * finalScale);
                    frameBlue[i] = static_cast<uint8_t>(static_cast<float>(frameBlue[i]) * finalScale);
                }
            }

            void paint()
            {
                if (strip == nullptr)
                {
                    return;
                }
                for (uint16_t i = 0; i < ledCount; ++i)
                {
                    led_strip_set_pixel(strip, i, frameRed[i], frameGreen[i], frameBlue[i]);
                }
                led_strip_refresh(strip);
            }

            void fillSolid(uint8_t _red, uint8_t _green, uint8_t _blue)
            {
                for (uint16_t i = 0; i < ledCount; ++i)
                {
                    setPixel(i, _red, _green, _blue);
                }
            }

            void buildFrame()
            {
                if (manual)
                {
                    fillSolid(manualRed, manualGreen, manualBlue);
                    return;
                }

                switch (currentMode)
                {
                    case Mode::off:
                        fillSolid(0, 0, 0);
                        break;
                    case Mode::boot:
                    {
                        const uint16_t head = static_cast<uint16_t>(phase % (ledCount * 2));
                        for (uint16_t i = 0; i < ledCount; ++i)
                        {
                            const uint16_t distance = static_cast<uint16_t>(
                                (head >= ledCount) ? (ledCount * 2 - 1 - head) : head);
                            setPixel(i, 0, 0, 0);
                            if (i == distance)
                            {
                                setPixel(i, 40, 120, 200);
                            }
                        }
                        break;
                    }
                    case Mode::idle:
                        fillSolid(0, 60, 10);
                        break;
                    case Mode::moving:
                    {
                        const uint16_t extent = static_cast<uint16_t>(
                            (progress / 100.0f) * static_cast<float>(ledCount - 1) + 0.5f);
                        for (uint16_t i = 0; i < ledCount; ++i)
                        {
                            if (i <= extent)
                            {
                                setPixel(i, 0, 90, 255);
                            }
                            else
                            {
                                setPixel(i, 4, 4, 12);
                            }
                        }
                        break;
                    }
                    case Mode::holding:
                        fillSolid(180, 60, 0);
                        break;
                    case Mode::fault:
                    {
                        const bool lit = (phase % 8) < 4;
                        fillSolid(lit ? 220 : 0, 0, 0);
                        break;
                    }
                }
            }

            uint32_t nowMs()
            {
                return static_cast<uint32_t>(esp_timer_get_time() / 1000);
            }
        }

        bool begin(int _gpio, uint16_t _count)
        {
            ledCount = (_count < kMaxLeds) ? _count : kMaxLeds;

            led_strip_config_t stripConfig = {};
            stripConfig.strip_gpio_num = _gpio;
            stripConfig.max_leds = ledCount;
            stripConfig.led_model = LED_MODEL_WS2812;
            stripConfig.color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB;
            stripConfig.flags.invert_out = false;

            led_strip_rmt_config_t rmtConfig = {};
            rmtConfig.clk_src = RMT_CLK_SRC_DEFAULT;
            rmtConfig.resolution_hz = 10 * 1000 * 1000;
            rmtConfig.mem_block_symbols = 0;
            rmtConfig.flags.with_dma = true;

            const esp_err_t err = led_strip_new_rmt_device(&stripConfig, &rmtConfig, &strip);
            if (err != ESP_OK)
            {
                strip = nullptr;
                ESP_LOGW(kTag, "led strip init failed: %s", esp_err_to_name(err));
                return false;
            }

            currentMode = Mode::boot;
            manual = false;
            phase = 0;
            buildFrame();
            scaleFrame();
            paint();
            ESP_LOGI(kTag, "ready: %u leds on gpio %d", static_cast<unsigned>(ledCount), _gpio);
            return true;
        }

        bool isReady()
        {
            return strip != nullptr;
        }

        bool isManual()
        {
            return manual;
        }

        void setBrightness(uint8_t _percent)
        {
            brightness = (_percent > 100) ? 100 : _percent;
        }

        void setMode(Mode _mode)
        {
            if (currentMode != _mode)
            {
                phase = 0;
            }
            currentMode = _mode;
            manual = false;
        }

        void setProgress(float _openingPercent)
        {
            progress = _openingPercent;
        }

        void setManual(uint8_t _red, uint8_t _green, uint8_t _blue)
        {
            manual = true;
            manualRed = _red;
            manualGreen = _green;
            manualBlue = _blue;
        }

        void update()
        {
            if (strip == nullptr)
            {
                return;
            }
            const uint32_t now = nowMs();
            if (now - lastPaintMs < 40)
            {
                return;
            }
            lastPaintMs = now;
            ++phase;

            buildFrame();
            scaleFrame();
            paint();
        }

        size_t formatInfo(char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }
            const int written = snprintf(_buffer, _size, "leds=%u bright=%u mode=%u manual=%d",
                                         static_cast<unsigned>(ledCount),
                                         static_cast<unsigned>(brightness),
                                         static_cast<unsigned>(currentMode),
                                         manual ? 1 : 0);
            if (written < 0)
            {
                return 0;
            }
            return (static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : _size - 1;
        }
    }
}
