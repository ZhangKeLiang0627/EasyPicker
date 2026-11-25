#include <Adafruit_NeoPixel.h>
#include "../hal_board.h"
#include "../hal_config.h"

namespace
{
    Adafruit_NeoPixel strip(HAL_RGB_LED_COUNT, HAL_PIN_RGB_DATA, NEO_GRB + NEO_KHZ800);
    RGB::Color currentColor;
} // namespace

void HAL_Board::rgbInit()
{
    strip.begin();
    strip.setBrightness(HAL_RGB_BRIGHTNESS);
    strip.clear();
    strip.show();
}

void HAL_Board::rgbSetAll(const RGB::Color& color) { currentColor = color; }

void HAL_Board::rgbShow()
{
    strip.fill(strip.Color(currentColor.r, currentColor.g, currentColor.b), 0, HAL_RGB_LED_COUNT);
    strip.show();
}
