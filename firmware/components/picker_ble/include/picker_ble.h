#pragma once

#include <cstddef>
#include <cstdint>

namespace picker
{
    namespace ble
    {
        using LineHandler = void (*)(const char* _line);
        using ConnectionHandler = void (*)(bool _connected);

        bool begin(LineHandler _onLine);
        void setConnectionHandler(ConnectionHandler _handler);
        const char* name();
        void sendReply(const char* _line);
        size_t formatInfo(char* _buffer, size_t _size);
        void sendTelemetry(const uint8_t* _frame, size_t _length);
        uint8_t streamHz();
        bool setStreamHz(uint8_t _hz);
    }
}
