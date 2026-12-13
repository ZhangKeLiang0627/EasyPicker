#pragma once

#include <cstddef>
#include <cstdint>

namespace picker
{
    namespace can
    {
        struct Info
        {
            bool running;
            bool busOff;
            uint32_t rxCount;
            uint32_t txCount;
            uint32_t errorCount;
            uint32_t rejectedBroadcastCount;
            uint32_t shortFrameCount;
            uint8_t nodeId;
        };

        bool begin(int _txGpio, int _rxGpio, uint32_t _bitrate, uint8_t _nodeId);
        bool restart(uint8_t _nodeId);
        void stop();
        bool isRunning();
        void setNodeId(uint8_t _nodeId);
        void poll();
        Info info();
        size_t formatInfo(char* _buffer, size_t _size);
        void sendStatusEvent();
        bool silenceExpired();
        void disarmSilence();
    }
}
