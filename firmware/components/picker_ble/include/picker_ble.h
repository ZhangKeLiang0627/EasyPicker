#pragma once

#include <cstddef>

namespace picker
{
    namespace ble
    {
        using LineHandler = void (*)(const char* _line);

        bool begin(LineHandler _onLine);
        const char* name();
        void sendReply(const char* _line);
        size_t formatInfo(char* _buffer, size_t _size);
    }
}
