#include "picker_gripper.h"

#include <cmath>
#include <cstdio>

namespace picker
{
    namespace gripper
    {
        namespace
        {
            BoardHooks board = {};
            State state = State::disabled;
            ObjectStatus object = ObjectStatus::atTarget;
            FaultCode fault = FaultCode::none;
            bool calibrated = false;

            float readHook(float (*_hook)(), float _fallback)
            {
                return (_hook != nullptr) ? _hook() : _fallback;
            }
        }

        void begin(const BoardHooks& _hooks)
        {
            board = _hooks;
            state = State::disabled;
            object = ObjectStatus::atTarget;
            fault = FaultCode::none;
        }

        void start()
        {
            fault = FaultCode::none;
            object = ObjectStatus::atTarget;
            if (board.holdPosition != nullptr)
            {
                board.holdPosition();
            }
            if (board.enableMotor != nullptr)
            {
                board.enableMotor();
            }
            state = State::idle;
        }

        void stop()
        {
            if (board.holdPosition != nullptr)
            {
                board.holdPosition();
            }
            if (board.disableMotor != nullptr)
            {
                board.disableMotor();
            }
            state = State::disabled;
            object = ObjectStatus::atTarget;
        }

        Status status()
        {
            Status result;
            result.state = state;
            result.object = object;
            result.calibrated = calibrated;
            result.openingPercent = NAN;
            result.currentA = readHook(board.motorCurrentA, NAN);
            result.temperatureC = readHook(board.boardTemperatureC, NAN);
            result.fault = fault;
            return result;
        }

        size_t formatStatus(const Status& _status, char* _buffer, size_t _size)
        {
            if (_buffer == nullptr || _size == 0)
            {
                return 0;
            }

            const int written = snprintf(_buffer,
                                         _size,
                                         "%u %u %.1f %.3f %.1f 0x%02X",
                                         static_cast<unsigned>(_status.state),
                                         static_cast<unsigned>(_status.object),
                                         static_cast<double>(_status.openingPercent),
                                         static_cast<double>(_status.currentA),
                                         static_cast<double>(_status.temperatureC),
                                         static_cast<unsigned>(_status.fault));
            if (written < 0)
            {
                return 0;
            }
            return (static_cast<size_t>(written) < _size) ? static_cast<size_t>(written) : _size - 1;
        }
    }
}
