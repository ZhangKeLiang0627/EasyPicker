#pragma once

#include <cstddef>

#include "picker_link.h"

namespace picker
{
    namespace proto
    {
        using LineSink = void (*)(const char* _line);

        void begin(LineSink _sink);
        bool parse(link::Source _source, const char* _line, link::Command& _command);
        void execute(const link::Command& _command);
    }
}
