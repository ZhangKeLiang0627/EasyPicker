#pragma once

#include "picker_gripper.h"

namespace picker
{
    namespace motor
    {
        bool begin();
        bool isFocRestored();
        bool startTask();
        void park();
        bool driverFault();
        void fillHooks(gripper::BoardHooks& _hooks);
        void handleDebugLine(const char* _line);
    }
}
