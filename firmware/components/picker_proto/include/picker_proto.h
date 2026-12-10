#pragma once

#include <cstddef>

namespace picker
{
    namespace proto
    {
        using LineSink = void (*)(const char* _line);

        void begin(LineSink _sink);
        bool handleLine(const char* _line);
    }
}
