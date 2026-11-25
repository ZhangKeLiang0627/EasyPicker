#pragma once
#include <cstdint>

namespace ADC_CAL
{
constexpr uint8_t kMaxPoints = 6;

struct Point
{
    uint16_t raw = 0;
    float millivolts = 0.0f;
};

class Curve
{
public:
    bool addPoint(uint16_t raw, float millivolts);
    float toMillivolts(uint16_t raw) const;

    bool isCalibrated() const { return count >= 2; }
    uint8_t pointCount() const { return count; }
    void clear() { count = 0; }

    const Point& point(uint8_t index) const { return points[index]; }

private:
    Point points[kMaxPoints];
    uint8_t count = 0;
};
} // namespace ADC_CAL
