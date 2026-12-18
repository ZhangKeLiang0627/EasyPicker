#include "picker_link.h"

#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace picker
{
    namespace link
    {
        namespace
        {
            constexpr const char* kTag = "picker_link";
            constexpr const char* kSecNamespace = "picker_sec";
            constexpr const char* kPinKey = "pin";
            constexpr uint32_t kPinModulo = 1000000u;
            constexpr uint8_t kUnlockMaxFailures = 5;
            constexpr int64_t kUnlockLockoutMs = 10000;
            constexpr int64_t kRateWindowMs = 1000;
            // Request/response scripts over BLE run at ~15-20 commands/s; 40/s leaves
            // headroom for those while still stopping floods before the 16-deep queue.
            constexpr uint8_t kRateMaxPerWindow = 40;

            constexpr size_t kSourceCount = static_cast<size_t>(Source::count);
            constexpr size_t kQueueDepth = 16;
            constexpr UBaseType_t kCommandTaskPriority = 5;
            constexpr uint32_t kCommandTaskStack = 6144;

            struct Channel
            {
                bool locked;
                uint8_t failures;
                int64_t lockoutUntilMs;
                int64_t rateStartMs;
                uint8_t rateCount;
            };

            StaticQueue_t queueStorage = {};
            uint8_t queueBuffer[kQueueDepth * sizeof(Command)] = {};
            QueueHandle_t queue = nullptr;
            TaskHandle_t commandTaskHandle = nullptr;
            ExecuteFn executeHandler = nullptr;
            DebugFn debugHandler = nullptr;
            LineSink channelSinks[kSourceCount] = {};
            int8_t activeSourceIndex = -1;

            Channel channels[kSourceCount] = {};
            uint32_t pinValue = 0;
            char pinText[8] = "000000";
            volatile bool abortFlag = false;

            int64_t nowMs()
            {
                return esp_timer_get_time() / 1000;
            }

            void loadOrCreatePin()
            {
                nvs_handle_t handle = 0;
                if (nvs_open(kSecNamespace, NVS_READWRITE, &handle) != ESP_OK)
                {
                    pinValue = esp_random() % kPinModulo;
                    snprintf(pinText, sizeof(pinText), "%06u", static_cast<unsigned>(pinValue));
                    ESP_LOGW(kTag, "nvs unavailable, volatile BLE PIN %s", pinText);
                    return;
                }
                uint32_t stored = 0;
                bool created = false;
                const esp_err_t err = nvs_get_u32(handle, kPinKey, &stored);
                if (err != ESP_OK || stored >= kPinModulo)
                {
                    stored = esp_random() % kPinModulo;
                    if (nvs_set_u32(handle, kPinKey, stored) == ESP_OK)
                    {
                        nvs_commit(handle);
                        created = true;
                    }
                    else
                    {
                        ESP_LOGW(kTag, "ble pin persist failed");
                    }
                }
                nvs_close(handle);
                pinValue = stored;
                snprintf(pinText, sizeof(pinText), "%06u", static_cast<unsigned>(pinValue));
                ESP_LOGI(kTag, "BLE PIN %s (%s; serial is the trust root)", pinText, created ? "generated" : "stored");
            }

            bool isAbortCommand(const Command& _command)
            {
                return _command.kind == Kind::control &&
                       (strcmp(_command.keyword, "STOP") == 0 || strcmp(_command.keyword, "DISABLE") == 0);
            }

            bool isSafetyCommand(const Command& _command)
            {
                return isAbortCommand(_command) ||
                       (_command.kind == Kind::control &&
                        (strcmp(_command.keyword, "UNLOCK") == 0 || strcmp(_command.keyword, "LOCK") == 0));
            }

            void commandTask(void*)
            {
                Command command = {};
                while (true)
                {
                    if (xQueueReceive(queue, &command, portMAX_DELAY) != pdTRUE)
                    {
                        continue;
                    }
                    // The abort request has served its purpose once the STOP/DISABLE that
                    // set it (or any later command) reaches the front of the queue.
                    abortFlag = false;
                    activeSourceIndex = static_cast<int8_t>(command.source);
                    if (command.kind == Kind::debug)
                    {
                        if (debugHandler != nullptr)
                        {
                            debugHandler(command.line);
                        }
                    }
                    else if (executeHandler != nullptr)
                    {
                        executeHandler(command);
                    }
                    activeSourceIndex = -1;
                }
            }

            size_t sourceIndex(Source _source)
            {
                return static_cast<size_t>(_source);
            }
        }

        bool begin(ExecuteFn _execute, DebugFn _debug)
        {
            executeHandler = _execute;
            debugHandler = _debug;
            for (size_t i = 0; i < kSourceCount; ++i)
            {
                channels[i] = Channel{};
                channels[i].locked = (i != sourceIndex(Source::uart));
            }
            loadOrCreatePin();
            queue = xQueueCreateStatic(kQueueDepth, sizeof(Command), queueBuffer, &queueStorage);
            if (queue == nullptr)
            {
                return false;
            }
            const BaseType_t created = xTaskCreatePinnedToCore(commandTask, "command", kCommandTaskStack, nullptr,
                                                               kCommandTaskPriority, &commandTaskHandle, 0);
            return created == pdPASS;
        }

        SubmitResult submit(const Command& _command)
        {
            if (queue == nullptr)
            {
                return SubmitResult::full;
            }
            const bool abortCommand = isAbortCommand(_command);
            if (abortCommand)
            {
                // Set before queuing: the running command may poll the flag while the
                // STOP is still waiting behind it in the queue.
                abortFlag = true;
            }
            const size_t index = sourceIndex(_command.source);
            if (index < kSourceCount && _command.source != Source::uart && !isSafetyCommand(_command))
            {
                Channel& channel = channels[index];
                const int64_t now = nowMs();
                if (now - channel.rateStartMs >= kRateWindowMs)
                {
                    channel.rateStartMs = now;
                    channel.rateCount = 0;
                }
                if (channel.rateCount >= kRateMaxPerWindow)
                {
                    return SubmitResult::rateLimited;
                }
                ++channel.rateCount;
            }
            return (xQueueSend(queue, &_command, 0) == pdTRUE) ? SubmitResult::ok : SubmitResult::full;
        }

        void registerChannel(Source _source, LineSink _sink)
        {
            const size_t index = sourceIndex(_source);
            if (index < kSourceCount)
            {
                channelSinks[index] = _sink;
            }
        }

        void respond(const char* _line)
        {
            if (_line == nullptr)
            {
                return;
            }
            if (activeSourceIndex >= 0 && xTaskGetCurrentTaskHandle() == commandTaskHandle)
            {
                const size_t index = static_cast<size_t>(activeSourceIndex);
                if (index < kSourceCount && channelSinks[index] != nullptr)
                {
                    channelSinks[index](_line);
                }
                return;
            }
            for (size_t i = 0; i < kSourceCount; ++i)
            {
                if (channelSinks[i] != nullptr)
                {
                    channelSinks[i](_line);
                }
            }
        }

        bool isLocked(Source _source)
        {
            const size_t index = sourceIndex(_source);
            if (index >= kSourceCount)
            {
                return true;
            }
            return channels[index].locked;
        }

        void setLocked(Source _source, bool _locked)
        {
            const size_t index = sourceIndex(_source);
            if (index >= kSourceCount)
            {
                return;
            }
            if (_source == Source::uart)
            {
                channels[index].locked = false;
                channels[index].failures = 0;
                return;
            }
            channels[index].locked = _locked;
            if (!_locked)
            {
                channels[index].failures = 0;
            }
        }

        void lock(Source _source)
        {
            setLocked(_source, true);
        }

        UnlockResult unlock(Source _source, uint32_t _pin)
        {
            if (_source == Source::uart)
            {
                return UnlockResult::ok;
            }
            const size_t index = sourceIndex(_source);
            if (index >= kSourceCount)
            {
                return UnlockResult::badPin;
            }
            Channel& channel = channels[index];
            const int64_t now = nowMs();
            if (now < channel.lockoutUntilMs)
            {
                return UnlockResult::lockedOut;
            }
            if (_pin == pinValue)
            {
                channel.locked = false;
                channel.failures = 0;
                return UnlockResult::ok;
            }
            if (++channel.failures >= kUnlockMaxFailures)
            {
                channel.failures = 0;
                channel.lockoutUntilMs = now + kUnlockLockoutMs;
                return UnlockResult::lockedOut;
            }
            return UnlockResult::badPin;
        }

        const char* pin()
        {
            return pinText;
        }

        bool abortRequested()
        {
            return abortFlag;
        }
    }
}
