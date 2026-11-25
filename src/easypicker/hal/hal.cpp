#include "hal.h"
#include <Arduino.h>

HAL* HAL::instance = nullptr;

HAL* HAL::Get() { return instance; }

bool HAL::Check() { return instance != nullptr; }

bool HAL::Inject(HAL* hal)
{
    if (instance != nullptr || hal == nullptr)
    {
        return false;
    }

    instance = hal;
    instance->init();
    return true;
}

void HAL::Destroy()
{
    if (instance == nullptr)
    {
        return;
    }

    delete instance;
    instance = nullptr;
}

void HAL::delay(uint32_t milliseconds) { ::delay(milliseconds); }

uint32_t HAL::millis() { return ::millis(); }

void HAL::reboot() { ESP.restart(); }

bool HAL::CanTakeLastRx(CAN::Frame& frame)
{
    if (!instance->canHasPendingRx)
    {
        return false;
    }

    frame = instance->canLastRx;
    instance->canHasPendingRx = false;
    return true;
}
