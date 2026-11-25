#include "adc_cal.h"

namespace ADC_CAL
{
bool Curve::addPoint(uint16_t raw, float millivolts)
{
    uint8_t slot = 0;
    while (slot < count && points[slot].raw < raw)
    {
        slot++;
    }

    if (slot < count && points[slot].raw == raw)
    {
        points[slot].millivolts = millivolts;
        return true;
    }

    if (count >= kMaxPoints)
    {
        return false;
    }

    for (uint8_t index = count; index > slot; index--)
    {
        points[index] = points[index - 1];
    }

    points[slot].raw = raw;
    points[slot].millivolts = millivolts;
    count++;
    return true;
}

float Curve::toMillivolts(uint16_t raw) const
{
    if (count == 0)
    {
        return 0.0f;
    }

    if (count == 1 || raw <= points[0].raw)
    {
        return points[0].millivolts;
    }

    if (raw >= points[count - 1].raw)
    {
        return points[count - 1].millivolts;
    }

    uint8_t upper = 1;
    while (upper < count && points[upper].raw < raw)
    {
        upper++;
    }

    const Point& low = points[upper - 1];
    const Point& high = points[upper];
    const float span = static_cast<float>(high.raw - low.raw);
    const float ratio = static_cast<float>(raw - low.raw) / span;
    return low.millivolts + (high.millivolts - low.millivolts) * ratio;
}
} // namespace ADC_CAL
