#include "picker_link.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

namespace picker
{
    namespace link
    {
        namespace
        {
            constexpr size_t kSourceCount = static_cast<size_t>(Source::count);
            constexpr size_t kQueueDepth = 16;
            constexpr UBaseType_t kCommandTaskPriority = 5;
            constexpr uint32_t kCommandTaskStack = 6144;

            StaticQueue_t queueStorage = {};
            uint8_t queueBuffer[kQueueDepth * sizeof(Command)] = {};
            QueueHandle_t queue = nullptr;
            TaskHandle_t commandTaskHandle = nullptr;
            ExecuteFn executeHandler = nullptr;
            DebugFn debugHandler = nullptr;
            LineSink channelSinks[kSourceCount] = {};
            int8_t activeSourceIndex = -1;

            void commandTask(void*)
            {
                Command command = {};
                while (true)
                {
                    if (xQueueReceive(queue, &command, portMAX_DELAY) != pdTRUE)
                    {
                        continue;
                    }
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
        }

        bool begin(ExecuteFn _execute, DebugFn _debug)
        {
            executeHandler = _execute;
            debugHandler = _debug;
            queue = xQueueCreateStatic(kQueueDepth, sizeof(Command), queueBuffer, &queueStorage);
            if (queue == nullptr)
            {
                return false;
            }
            const BaseType_t created = xTaskCreatePinnedToCore(commandTask, "command", kCommandTaskStack, nullptr,
                                                               kCommandTaskPriority, &commandTaskHandle, 0);
            return created == pdPASS;
        }

        bool submit(const Command& _command)
        {
            if (queue == nullptr)
            {
                return false;
            }
            return xQueueSend(queue, &_command, 0) == pdTRUE;
        }

        void registerChannel(Source _source, LineSink _sink)
        {
            const size_t index = static_cast<size_t>(_source);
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
    }
}
