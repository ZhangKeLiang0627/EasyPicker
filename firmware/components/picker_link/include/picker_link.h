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

        enum class SubmitResult : uint8_t
        {
            ok,
            full,
            rateLimited,
        };

        enum class UnlockResult : uint8_t
        {
            ok,
            badPin,
            lockedOut,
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
        SubmitResult submit(const Command& _command);
        void registerChannel(Source _source, LineSink _sink);
        void respond(const char* _line);

        // Per-channel lock state. UART is the serial trust root and can never be locked.
        bool isLocked(Source _source);
        void setLocked(Source _source, bool _locked);
        void lock(Source _source);
        UnlockResult unlock(Source _source, uint32_t _pin);
        const char* pin();

        // Set when a producer queues !STOP / !DISABLE; long-running commands poll it
        // to bail out early. Cleared by commandTask before each command it executes.
        bool abortRequested();
    }
}
