#pragma once

#include <cstddef>
#include <cstdint>

namespace picker
{
    namespace link
    {
        enum class Source : uint8_t
        {
            uart = 0,
            ble,
            espNow,
            wifi,
            count,
        };

        enum class Kind : uint8_t
        {
            control,
            query,
            motion,
            debug,
        };

        struct Command
        {
            Source source;
            Kind kind;
            uint8_t sequence;
            char symbol;
            char keyword[16];
            char line[64];
        };

        using LineSink = void (*)(const char* _line);
        using ExecuteFn = void (*)(const Command& _command);
        using DebugFn = void (*)(const char* _line);

        bool begin(ExecuteFn _execute, DebugFn _debug);
        bool submit(const Command& _command);
        void registerChannel(Source _source, LineSink _sink);
        void respond(const char* _line);
    }
}
