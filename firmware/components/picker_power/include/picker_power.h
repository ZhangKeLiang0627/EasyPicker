#pragma once

#include <stddef.h>

namespace picker
{
    namespace power
    {
        bool begin(int _ntcPin);
        void poll();

        bool available();
        float temperatureC();
        float voltageMillivolts();
        float ntcOhm();

        size_t formatInfo(char* _buffer, size_t _size);
    }
}
