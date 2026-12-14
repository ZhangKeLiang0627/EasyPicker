#pragma once

#include <stddef.h>

namespace picker
{
    namespace power
    {
        bool begin(int _ntcPin, int _busPin);
        void poll();

        bool available();
        float temperatureC();
        float ntcMillivolts();
        float ntcOhm();

        bool busValid();
        float busVolts();
        float busMillivolts();

        size_t formatInfo(char* _buffer, size_t _size);
    }
}
