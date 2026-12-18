#include "picker_led.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "nvs.h"

namespace picker
{
    namespace led
    {
        namespace
        {
            constexpr const char* kTag = "picker_led";
            constexpr const char* kSettingsNamespace = "picker_led";
            constexpr const char* kSettingsKey = "cfg";
            constexpr uint32_t kSettingsMagic = 0x4C454431;

            constexpr uint16_t kMaxLeds = 64;
            constexpr uint32_t kRenderPeriodMs = 20;
            constexpr uint32_t kRenderStack = 3072;
            constexpr UBaseType_t kRenderPriority = 3;

            constexpr float kMilliampPerChannelFull = 20.0f;
            constexpr uint16_t kDefaultMilliampBudget = 1440;

            constexpr uint32_t kBootSweepMs = 1400;
            constexpr uint32_t kBootHoldMs = 1000;
            constexpr uint8_t kBootTrailRed = 96;
            constexpr uint8_t kBootTrailGreen = 62;
            constexpr uint8_t kBootTrailBlue = 38;

            constexpr uint32_t kAlignLapMs = 1800;
            constexpr uint16_t kAlignTail = 5;
            constexpr uint32_t kAlignFadeMs = 320;

            constexpr uint32_t kCheckStageMs = 180;
            constexpr uint8_t kCheckStages = 3;
            constexpr uint32_t kCheckSealMs = 110;

            constexpr uint32_t kIdlePeriodMs = 4000;
            constexpr uint32_t kIdleDipMs = 1000;
            constexpr float kIdleLevel = 0.85f;
            constexpr float kIdleDipLevel = 0.30f;

            constexpr uint32_t kSetupPeriodMs = 1600;
            constexpr uint32_t kSetupRiseMs = 220;
            constexpr uint32_t kSetupFallMs = 620;
            constexpr float kSetupFloor = 0.10f;

            constexpr uint32_t kHoldCycleMs = 2400;
            constexpr uint32_t kHoldBlinkStartMs = 1560;
            constexpr uint32_t kHoldBlinkOnMs = 110;
            constexpr uint32_t kHoldBlinkOffMs = 120;

            constexpr uint32_t kFaultPhaseMs = 500;

            constexpr uint32_t kCodeOnMs = 150;
            constexpr uint32_t kCodeGapMs = 170;
            constexpr uint32_t kCodeRestMs = 1500;

            constexpr uint8_t kStandbyLevel = 46;

            struct Settings
            {
                uint32_t magic;
                uint8_t peak;
                uint16_t milliamp;
                uint8_t offset;
                uint8_t reverse;
            };

            struct Snapshot
            {
                Mode mode;
                Reason reason;
                float progress;
                bool manual;
                int manualIndex;
                uint8_t red;
                uint8_t green;
                uint8_t blue;
                uint8_t peak;
                uint16_t milliamp;
                uint32_t elapsedMs;
                uint8_t offset;
                bool reverse;
            };

            portMUX_TYPE stateLock = portMUX_INITIALIZER_UNLOCKED;

            led_strip_handle_t strip = nullptr;
            uint16_t ledCount = 0;
            uint8_t peak = 200;
            uint16_t milliampBudget = kDefaultMilliampBudget;
            uint8_t mapOffset = 0;
            bool mapReverse = false;

            Mode currentMode = Mode::off;
            Reason blockReason = Reason::none;
            float progress = 0.0f;
            bool manual = false;
            int manualIndex = -1;
            uint8_t manualRed = 0;
            uint8_t manualGreen = 0;
            uint8_t manualBlue = 0;

            uint32_t modeSinceMs = 0;
            TaskHandle_t renderTaskHandle = nullptr;
            uint8_t frameRed[kMaxLeds] = {};
            uint8_t frameGreen[kMaxLeds] = {};
            uint8_t frameBlue[kMaxLeds] = {};
            portMUX_TYPE frameLock = portMUX_INITIALIZER_UNLOCKED;
            uint8_t publishedRgb[kMaxLeds * 3] = {};
            uint16_t publishedCount = 0;

            uint32_t nowMs()
            {
                return static_cast<uint32_t>(esp_timer_get_time() / 1000);
            }

            float clampf(float _value, float _low, float _high)
            {
                if (_value < _low)
                {
                    return _low;
                }
                return (_value > _high) ? _high : _value;
            }

            float smoothstep01(float _value)
            {
                const float clamped = clampf(_value, 0.0f, 1.0f);
                return clamped * clamped * (3.0f - 2.0f * clamped);
            }

            uint8_t scaled(uint8_t _value, float _scale)
            {
                const float out = static_cast<float>(_value) * _scale;
                if (!(out > 0.0f))
                {
                    return 0;
                }
                return (out >= 255.0f) ? 255 : static_cast<uint8_t>(out + 0.5f);
            }

            Snapshot takeSnapshot()
            {
                Snapshot snapshot = {};
                portENTER_CRITICAL(&stateLock);
                snapshot.mode = currentMode;
                snapshot.reason = blockReason;
                snapshot.progress = progress;
                snapshot.manual = manual;
                snapshot.manualIndex = manualIndex;
                snapshot.red = manualRed;
                snapshot.green = manualGreen;
                snapshot.blue = manualBlue;
                snapshot.peak = peak;
                snapshot.milliamp = milliampBudget;
                snapshot.elapsedMs = nowMs() - modeSinceMs;
                snapshot.offset = mapOffset;
                snapshot.reverse = mapReverse;
                portEXIT_CRITICAL(&stateLock);
                return snapshot;
            }

            void setPixel(uint16_t _slot, uint8_t _red, uint8_t _green, uint8_t _blue)
            {
                if (_slot >= kMaxLeds)
                {
                    return;
                }
                frameRed[_slot] = _red;
                frameGreen[_slot] = _green;
                frameBlue[_slot] = _blue;
            }

            void fillSolid(uint8_t _red, uint8_t _green, uint8_t _blue)
            {
                for (uint16_t i = 0; i < ledCount; ++i)
                {
                    setPixel(i, _red, _green, _blue);
                }
            }

            uint8_t reasonBlinkCount(Reason _reason)
            {
                switch (_reason)
                {
                    case Reason::noSupply:
                        return 1;
                    case Reason::overtemperature:
                        return 2;
                    case Reason::driverFault:
                        return 3;
                    case Reason::encoder:
                        return 4;
                    case Reason::notCalibrated:
                        return 5;
                    case Reason::none:
                    default:
                        return 6;
                }
            }

            void reasonColor(Reason _reason, uint8_t& _red, uint8_t& _green, uint8_t& _blue)
            {
                if (_reason == Reason::notCalibrated)
                {
                    _red = 230;
                    _green = 230;
                    _blue = 230;
                    return;
                }
                _red = 255;
                _green = 0;
                _blue = 0;
            }

            void buildBoot(uint32_t _elapsed)
            {
                fillSolid(0, 0, 0);
                if (ledCount == 0)
                {
                    return;
                }
                if (_elapsed >= kBootSweepMs)
                {
                    // Between the sweep and the first real motion (driver init, encoder
                    // link-up) the ring would otherwise sit on a dead flat colour for
                    // over a second. A slow swell keeps it reading as "still working".
                    const float swell = 0.5f - 0.5f * cosf(static_cast<float>(_elapsed - kBootSweepMs) *
                                                            6.2831853f / static_cast<float>(kBootHoldMs));
                    const float level = 0.78f + 0.22f * swell;
                    fillSolid(scaled(150, level), scaled(104, level), scaled(66, level));
                    return;
                }
                const uint32_t step =
                    static_cast<uint32_t>(static_cast<uint64_t>(_elapsed) * ledCount / kBootSweepMs);
                const uint16_t head = static_cast<uint16_t>((step < ledCount) ? step : ledCount - 1);
                for (uint16_t i = 0; i <= head; ++i)
                {
                    if (i == head)
                    {
                        setPixel(i, 255, 186, 128);
                    }
                    else
                    {
                        setPixel(i, kBootTrailRed, kBootTrailGreen, kBootTrailBlue);
                    }
                }
            }

            void buildAlign(uint32_t _elapsed)
            {
                if (ledCount == 0)
                {
                    return;
                }
                // The boot ring is still warm white when this takes over; cutting it to
                // black for a 40 ms gap reads as a flicker. Carry the warm level down
                // underneath the trail instead and let it die out as the trail speeds in.
                if (_elapsed < kAlignFadeMs)
                {
                    const float carry =
                        1.0f - smoothstep01(static_cast<float>(_elapsed) / static_cast<float>(kAlignFadeMs));
                    fillSolid(scaled(150, carry), scaled(104, carry), scaled(66, carry));
                }
                else
                {
                    fillSolid(0, 0, 0);
                }

                const float slotMs = static_cast<float>(kAlignLapMs) / static_cast<float>(ledCount);
                const uint16_t head =
                    static_cast<uint16_t>(static_cast<uint32_t>(static_cast<float>(_elapsed) / slotMs) % ledCount);
                for (uint16_t tail = 0; tail <= kAlignTail; ++tail)
                {
                    const uint16_t slot = static_cast<uint16_t>((head + ledCount - tail) % ledCount);
                    const float falloff = 1.0f - static_cast<float>(tail) / static_cast<float>(kAlignTail + 1);
                    setPixel(slot, scaled(0, falloff), scaled(200, falloff), scaled(255, falloff));
                }
            }

            void buildCheck(uint32_t _elapsed)
            {
                fillSolid(0, 0, 0);
                if (ledCount == 0)
                {
                    return;
                }
                const uint32_t sequenceMs = static_cast<uint32_t>(kCheckStages) * kCheckStageMs;
                if (_elapsed >= sequenceMs + kCheckSealMs)
                {
                    fillSolid(0, 210, 130);
                    return;
                }
                if (_elapsed >= sequenceMs)
                {
                    const float level = smoothstep01(static_cast<float>(_elapsed - sequenceMs) /
                                                     static_cast<float>(kCheckSealMs));
                    fillSolid(0, scaled(230, level), scaled(150, level));
                    return;
                }

                const uint8_t stage = static_cast<uint8_t>(_elapsed / kCheckStageMs);
                const float rise =
                    static_cast<float>(_elapsed % kCheckStageMs) / static_cast<float>(kCheckStageMs);
                for (uint8_t i = 0; i <= stage && i < kCheckStages; ++i)
                {
                    // Passed stages drop to half. Without that the three segments read
                    // as one wipe and the ring never says "three things were checked,
                    // this is number two".
                    const float level = (i == stage) ? (0.45f + 0.55f * rise) : 0.55f;
                    const uint16_t begin = static_cast<uint16_t>(static_cast<uint32_t>(i) * ledCount / kCheckStages);
                    const uint16_t end = static_cast<uint16_t>(static_cast<uint32_t>(i + 1) * ledCount / kCheckStages);
                    for (uint16_t slot = begin; slot < end; ++slot)
                    {
                        setPixel(slot, 0, scaled(230, level), scaled(150, level));
                    }
                }
            }

            void buildBlinkCode(const Snapshot& _snapshot)
            {
                uint8_t red = 0;
                uint8_t green = 0;
                uint8_t blue = 0;
                reasonColor(_snapshot.reason, red, green, blue);

                const uint8_t count = reasonBlinkCount(_snapshot.reason);
                const uint32_t blinkSpan = static_cast<uint32_t>(count) * (kCodeOnMs + kCodeGapMs);
                const uint32_t phase = _snapshot.elapsedMs % (blinkSpan + kCodeRestMs);
                const bool lit = (phase < blinkSpan) && ((phase % (kCodeOnMs + kCodeGapMs)) < kCodeOnMs);
                if (!lit)
                {
                    fillSolid(0, 0, 0);
                    return;
                }
                fillSolid(red, green, blue);
            }

            void buildIdle(uint32_t _elapsed)
            {
                const uint32_t phase = _elapsed % kIdlePeriodMs;
                float level = kIdleLevel;
                if (phase < kIdleDipMs)
                {
                    const float dip = 0.5f - 0.5f * cosf(static_cast<float>(phase) * 6.2831853f /
                                                         static_cast<float>(kIdleDipMs));
                    level = kIdleLevel - (kIdleLevel - kIdleDipLevel) * dip;
                }
                fillSolid(0, scaled(235, level), scaled(150, level));
            }

            void buildSetup(uint32_t _elapsed)
            {
                // Nothing is broken, the unit just has no electrical zero and/or no
                // travel span yet, so it cannot move at all. Magenta is the only hue
                // left that no other mode uses, and a beat - quick rise, long decay -
                // reads as "waiting for you", where the fault square wave reads as
                // "something failed".
                const uint32_t phase = _elapsed % kSetupPeriodMs;
                float level = kSetupFloor;
                if (phase < kSetupRiseMs)
                {
                    const float rise = smoothstep01(static_cast<float>(phase) / static_cast<float>(kSetupRiseMs));
                    level = kSetupFloor + (1.0f - kSetupFloor) * rise;
                }
                else if (phase < kSetupRiseMs + kSetupFallMs)
                {
                    const float fall =
                        1.0f - static_cast<float>(phase - kSetupRiseMs) / static_cast<float>(kSetupFallMs);
                    level = kSetupFloor + (1.0f - kSetupFloor) * (fall * fall);
                }
                fillSolid(scaled(255, level), scaled(16, level), scaled(150, level));
            }

            void buildMoving(const Snapshot& _snapshot)
            {
                if (ledCount == 0)
                {
                    return;
                }
                fillSolid(3, 6, 12);
                const float span = clampf(_snapshot.progress, 0.0f, 100.0f) / 100.0f * static_cast<float>(ledCount);
                const uint16_t lit = static_cast<uint16_t>(span + 0.5f);
                for (uint16_t i = 0; i < ledCount && i < lit; ++i)
                {
                    const float depth = 1.0f - 0.35f * (static_cast<float>(i) / static_cast<float>(ledCount));
                    setPixel(i, 0, scaled(110, depth), scaled(255, depth));
                }
                if (lit > 0)
                {
                    setPixel(static_cast<uint16_t>(lit - 1), 150, 220, 255);
                }
            }

            void buildHolding(uint32_t _elapsed)
            {
                const uint32_t phase = _elapsed % kHoldCycleMs;
                const uint32_t secondStart = kHoldBlinkStartMs + kHoldBlinkOnMs + kHoldBlinkOffMs;
                const bool dim = (phase >= kHoldBlinkStartMs && phase < kHoldBlinkStartMs + kHoldBlinkOnMs) ||
                                 (phase >= secondStart && phase < secondStart + kHoldBlinkOnMs);
                fillSolid(dim ? 40 : 255, dim ? 22 : 140, 0);
            }

            void buildFault(uint32_t _elapsed)
            {
                const bool lit = (_elapsed % (kFaultPhaseMs * 2)) < kFaultPhaseMs;
                fillSolid(lit ? 255 : 0, 0, 0);
            }

            void buildFrame(const Snapshot& _snapshot)
            {
                if (_snapshot.manual)
                {
                    if (_snapshot.manualIndex < 0)
                    {
                        fillSolid(_snapshot.red, _snapshot.green, _snapshot.blue);
                        return;
                    }
                    fillSolid(0, 0, 0);
                    setPixel(static_cast<uint16_t>(_snapshot.manualIndex),
                             _snapshot.red,
                             _snapshot.green,
                             _snapshot.blue);
                    return;
                }

                switch (_snapshot.mode)
                {
                    case Mode::off:
                        fillSolid(0, 0, 0);
                        break;

                    case Mode::boot:
                        buildBoot(_snapshot.elapsedMs);
                        break;

                    case Mode::align:
                        buildAlign(_snapshot.elapsedMs);
                        break;

                    case Mode::check:
                        buildCheck(_snapshot.elapsedMs);
                        break;

                    case Mode::idle:
                        buildIdle(_snapshot.elapsedMs);
                        break;

                    case Mode::moving:
                        buildMoving(_snapshot);
                        break;

                    case Mode::holding:
                        buildHolding(_snapshot.elapsedMs);
                        break;

                    case Mode::fault:
                        buildFault(_snapshot.elapsedMs);
                        break;

                    case Mode::blocked:
                        buildBlinkCode(_snapshot);
                        break;

                    case Mode::standby:
                        fillSolid(kStandbyLevel, kStandbyLevel, kStandbyLevel);
                        break;

                    case Mode::setup:
                        buildSetup(_snapshot.elapsedMs);
                        break;
                }
            }

            void finishFrame(const Snapshot& _snapshot)
            {
                const float peakScale = _snapshot.manual ? 1.0f : static_cast<float>(_snapshot.peak) / 255.0f;

                float total = 0.0f;
                for (uint16_t i = 0; i < ledCount; ++i)
                {
                    total += static_cast<float>(frameRed[i]);
                    total += static_cast<float>(frameGreen[i]);
                    total += static_cast<float>(frameBlue[i]);
                }

                float scale = peakScale;
                if (_snapshot.milliamp > 0 && total > 0.0f)
                {
                    const float estimated = total * peakScale / 255.0f * kMilliampPerChannelFull;
                    if (estimated > static_cast<float>(_snapshot.milliamp))
                    {
                        scale *= static_cast<float>(_snapshot.milliamp) / estimated;
                    }
                }

                for (uint16_t i = 0; i < ledCount; ++i)
                {
                    frameRed[i] = scaled(frameRed[i], scale);
                    frameGreen[i] = scaled(frameGreen[i], scale);
                    frameBlue[i] = scaled(frameBlue[i], scale);
                }
            }

            uint16_t physicalIndex(uint16_t _slot, const Snapshot& _snapshot)
            {
                if (ledCount == 0)
                {
                    return 0;
                }
                uint16_t index = static_cast<uint16_t>((_slot + _snapshot.offset) % ledCount);
                if (_snapshot.reverse)
                {
                    index = static_cast<uint16_t>((ledCount - index) % ledCount);
                }
                return index;
            }

            void render()
            {
                if (strip == nullptr)
                {
                    return;
                }
                const Snapshot snapshot = takeSnapshot();
                buildFrame(snapshot);
                finishFrame(snapshot);
                // Publish a coherent physical-order copy for telemetry (phone/host twin).
                portENTER_CRITICAL(&frameLock);
                publishedCount = ledCount;
                for (uint16_t slot = 0; slot < ledCount; ++slot)
                {
                    const uint16_t index = physicalIndex(slot, snapshot);
                    publishedRgb[index * 3] = frameRed[slot];
                    publishedRgb[index * 3 + 1] = frameGreen[slot];
                    publishedRgb[index * 3 + 2] = frameBlue[slot];
                }
                portEXIT_CRITICAL(&frameLock);
                for (uint16_t slot = 0; slot < ledCount; ++slot)
                {
                    led_strip_set_pixel(strip,
                                        physicalIndex(slot, snapshot),
                                        frameRed[slot],
                                        frameGreen[slot],
                                        frameBlue[slot]);
                }
                led_strip_refresh(strip);
            }

            void renderTask(void*)
            {
                for (;;)
                {
                    render();
                    vTaskDelay(pdMS_TO_TICKS(kRenderPeriodMs));
                }
            }

            void loadSettings()
            {
                nvs_handle_t handle = 0;
                if (nvs_open(kSettingsNamespace, NVS_READONLY, &handle) != ESP_OK)
                {
                    return;
                }
                Settings stored = {};
                size_t length = sizeof(stored);
                const bool valid = nvs_get_blob(handle, kSettingsKey, &stored, &length) == ESP_OK &&
                                   length == sizeof(stored) && stored.magic == kSettingsMagic;
                nvs_close(handle);
                if (!valid)
                {
                    return;
                }
                peak = stored.peak;
                milliampBudget = stored.milliamp;
                mapOffset = stored.offset;
                mapReverse = stored.reverse != 0;
            }

            bool saveSettings()
            {
                nvs_handle_t handle = 0;
                if (nvs_open(kSettingsNamespace, NVS_READWRITE, &handle) != ESP_OK)
                {
                    return false;
                }
                Settings stored = {};
                stored.magic = kSettingsMagic;
                stored.peak = peak;
                stored.milliamp = milliampBudget;
                stored.offset = mapOffset;
                stored.reverse = static_cast<uint8_t>(mapReverse ? 1 : 0);
                const esp_err_t err = nvs_set_blob(handle, kSettingsKey, &stored, sizeof(stored));
                const esp_err_t commitErr = (err == ESP_OK) ? nvs_commit(handle) : err;
                nvs_close(handle);
                return commitErr == ESP_OK;
            }
        }

        bool begin(int _gpio, uint16_t _count)
        {
            ledCount = (_count < kMaxLeds) ? _count : kMaxLeds;
            loadSettings();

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

            portENTER_CRITICAL(&stateLock);
            currentMode = Mode::off;
            blockReason = Reason::none;
            manual = false;
            manualIndex = -1;
            modeSinceMs = nowMs();
            portEXIT_CRITICAL(&stateLock);

            render();

            if (xTaskCreatePinnedToCore(renderTask,
                                        "led",
                                        kRenderStack,
                                        nullptr,
                                        kRenderPriority,
                                        &renderTaskHandle,
                                        0) != pdPASS)
            {
                ESP_LOGW(kTag, "render task create failed, led frozen");
            }

            ESP_LOGI(kTag,
                     "ready: %u leds on gpio %d, peak=%u ma=%u offset=%u reverse=%d",
                     static_cast<unsigned>(ledCount),
                     _gpio,
                     static_cast<unsigned>(peak),
                     static_cast<unsigned>(milliampBudget),
                     static_cast<unsigned>(mapOffset),
                     mapReverse ? 1 : 0);
            return true;
        }

        bool isReady()
        {
            return strip != nullptr;
        }

        bool isManual()
        {
            bool value = false;
            portENTER_CRITICAL(&stateLock);
            value = manual;
            portEXIT_CRITICAL(&stateLock);
            return value;
        }

        void setMode(Mode _mode)
        {
            setMode(_mode, Reason::none);
        }

        void setMode(Mode _mode, Reason _reason)
        {
            portENTER_CRITICAL(&stateLock);
            if (currentMode != _mode || blockReason != _reason)
            {
                currentMode = _mode;
                blockReason = _reason;
                modeSinceMs = nowMs();
            }
            manual = false;
            manualIndex = -1;
            portEXIT_CRITICAL(&stateLock);
        }

        void setProgress(float _openingPercent)
        {
            portENTER_CRITICAL(&stateLock);
            progress = _openingPercent;
            portEXIT_CRITICAL(&stateLock);
        }

        void setManual(uint8_t _red, uint8_t _green, uint8_t _blue, int _index)
        {
            portENTER_CRITICAL(&stateLock);
            manual = true;
            manualIndex = (_index >= 0 && _index < static_cast<int>(ledCount)) ? _index : -1;
            manualRed = _red;
            manualGreen = _green;
            manualBlue = _blue;
            portEXIT_CRITICAL(&stateLock);
        }

        void setAuto()
        {
            portENTER_CRITICAL(&stateLock);
            manual = false;
            manualIndex = -1;
            portEXIT_CRITICAL(&stateLock);
        }

        bool applyParameter(const char* _key, float _value, float* _applied)
        {
            if (_key == nullptr || !std::isfinite(_value))
            {
                return false;
            }

            const float ringSpan = (ledCount > 0) ? static_cast<float>(ledCount) : 24.0f;
            float applied = _value;

            portENTER_CRITICAL(&stateLock);
            if (strcmp(_key, "led") == 0)
            {
                peak = static_cast<uint8_t>(clampf(_value, 0.0f, 255.0f));
                applied = static_cast<float>(peak);
            }
            else if (strcmp(_key, "ledma") == 0)
            {
                milliampBudget = static_cast<uint16_t>(clampf(_value, 0.0f, 5000.0f));
                applied = static_cast<float>(milliampBudget);
            }
            else if (strcmp(_key, "ledoff") == 0)
            {
                const float wrapped = fmodf(fmodf(_value, ringSpan) + ringSpan, ringSpan);
                mapOffset = static_cast<uint8_t>(wrapped);
                applied = static_cast<float>(mapOffset);
            }
            else if (strcmp(_key, "ledrev") == 0)
            {
                mapReverse = _value > 0.5f;
                applied = mapReverse ? 1.0f : 0.0f;
            }
            else
            {
                portEXIT_CRITICAL(&stateLock);
                return false;
            }
            portEXIT_CRITICAL(&stateLock);

            saveSettings();
            if (_applied != nullptr)
            {
                *_applied = applied;
            }
            return true;
        }

        size_t formatInfo(char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }

            uint16_t leds = 0;
            uint8_t peakValue = 0;
            uint16_t milliamp = 0;
            uint8_t offset = 0;
            bool reverse = false;
            unsigned mode = 0;
            unsigned reason = 0;
            int manualFlag = 0;

            portENTER_CRITICAL(&stateLock);
            leds = ledCount;
            peakValue = peak;
            milliamp = milliampBudget;
            offset = mapOffset;
            reverse = mapReverse;
            mode = static_cast<unsigned>(currentMode);
            reason = static_cast<unsigned>(blockReason);
            manualFlag = manual ? 1 : 0;
            portEXIT_CRITICAL(&stateLock);

            const int written = snprintf(_buffer,
                                         _size,
                                         "leds=%u peak=%u ma=%u off=%u rev=%d mode=%u reason=%u manual=%d",
                                         static_cast<unsigned>(leds),
                                         static_cast<unsigned>(peakValue),
                                         static_cast<unsigned>(milliamp),
                                         static_cast<unsigned>(offset),
                                         reverse ? 1 : 0,
                                         mode,
                                         reason,
                                         manualFlag);
            if (written < 0)
            {
                return 0;
            }
            return (static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : _size - 1;
        }

        uint16_t readFrame(uint8_t* _rgb, uint16_t _maxLeds)
        {
            if (_rgb == nullptr || _maxLeds == 0)
            {
                return 0;
            }
            portENTER_CRITICAL(&frameLock);
            uint16_t count = publishedCount;
            if (count > _maxLeds)
            {
                count = _maxLeds;
            }
            memcpy(_rgb, publishedRgb, static_cast<size_t>(count) * 3);
            portEXIT_CRITICAL(&frameLock);
            return count;
        }
    }
}
