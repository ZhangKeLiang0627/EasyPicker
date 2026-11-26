#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "soc/mcpwm_reg.h"

#include "esp_simplefoc.h"

#include "mt6816_sensor.h"

namespace
{
    constexpr const char* kTag = "easypicker";

    constexpr gpio_num_t kPinPwmA = GPIO_NUM_17;
    constexpr gpio_num_t kPinPwmB = GPIO_NUM_18;
    constexpr gpio_num_t kPinPwmC = GPIO_NUM_21;
    constexpr gpio_num_t kPinNSleep = GPIO_NUM_47;
    constexpr gpio_num_t kPinNFault = GPIO_NUM_48;

    constexpr gpio_num_t kPinEncCs = GPIO_NUM_38;
    constexpr gpio_num_t kPinEncSck = GPIO_NUM_13;
    constexpr gpio_num_t kPinEncMiso = GPIO_NUM_12;
    constexpr gpio_num_t kPinEncMosi = GPIO_NUM_11;

    constexpr int kPolePairs = 7;
    constexpr float kSupplyVoltage = 12.0f;
    constexpr float kVoltageLimit = 3.0f;

    constexpr uint32_t kFocPeriodUs = 100;
    constexpr int USE_LEDC_DRIVER = 1;
    constexpr float kTargetRevPerSec = 0.0f;

    BLDCDriver3PWM driver(kPinPwmA, kPinPwmB, kPinPwmC, kPinNSleep);
    BLDCMotor motor(kPolePairs);
    MT6816Sensor encoder(kPinEncSck, kPinEncMiso, kPinEncMosi, kPinEncCs);

    volatile float targetValue = kTargetRevPerSec * 6.2831853f;
    volatile bool motorEnabled = false;
    volatile uint32_t focRateHz = 0;
    volatile uint32_t focLoopCount = 0;
    volatile bool loopPaused = false;
    volatile uint32_t sensorCalls = 0;

    TaskHandle_t focTaskHandle = nullptr;

    void focTask(void*)
    {
        int64_t nextUs = esp_timer_get_time();
        uint32_t count = 0;
        int64_t windowStartUs = nextUs;

        while (true)
        {
            if (!loopPaused)
            {
                motor.loopFOC();
                motor.move(static_cast<float>(targetValue));
                focLoopCount = focLoopCount + 1;
            }

            nextUs += static_cast<int64_t>(kFocPeriodUs);
            const int64_t nowUs = esp_timer_get_time();
            if (nowUs > nextUs + static_cast<int64_t>(kFocPeriodUs) * 4)
            {
                nextUs = nowUs;
            }
            while (esp_timer_get_time() < nextUs)
            {
            }

            if (++count >= 1000u)
            {
                const int64_t elapsed = esp_timer_get_time() - windowStartUs;
                focRateHz = static_cast<uint32_t>(1000000LL * static_cast<int64_t>(count) / (elapsed > 0 ? elapsed : 1));
                count = 0;
                windowStartUs = esp_timer_get_time();
            }
        }
    }

    void applyMode(MotionControlType mode)
    {
        motor.controller = mode;
    }

    void handleLine(char* line)
    {
        const char key = line[0];
        const float value = static_cast<float>(atof(line + 1));

        switch (key)
        {
            case 'e':
                motorEnabled = value != 0.0f;
                if (motorEnabled)
                {
                    motor.enable();
                }
                else
                {
                    motor.disable();
                }
                printf("enable=%d\n", motorEnabled ? 1 : 0);
                break;
            case 'v':
                applyMode(MotionControlType::velocity);
                targetValue = value * 6.2831853f;
                printf("target=%.3f rev/s\n", value);
                break;
            case 't':
                applyMode(MotionControlType::velocity);
                targetValue = value;
                printf("target=%.3f rad/s\n", value);
                break;
            case 'x':
            {
                applyMode(MotionControlType::angle);
                const float delta = value * 0.0174532925f;
                targetValue = motor.shaft_angle + delta;
                printf("angle target=%.3f rad (delta %.1f deg)\n", static_cast<float>(targetValue), value);
                break;
            }
            case 'n':
                applyMode(MotionControlType::torque);
                targetValue = value;
                printf("torque=%.3f V\n", value);
                break;
            case 'p':
                motor.PID_velocity.P = value;
                printf("vel P=%.4f\n", value);
                break;
            case 'i':
                motor.PID_velocity.I = value;
                printf("vel I=%.4f\n", value);
                break;
            case 'k':
                motor.P_angle.P = value;
                printf("angle P=%.3f\n", value);
                break;
            case 's':
                printf("state: en=%d ctrl=%d tgt=%.3f | vel=%.3f rad/s (%.3f rev/s) | ang=%.3f rad | foc=%luHz | encErr=%lu magnet=%d\n",
                       motorEnabled ? 1 : 0,
                       static_cast<int>(motor.controller),
                       static_cast<float>(targetValue),
                       motor.shaft_velocity,
                       motor.shaft_velocity / 6.2831853f,
                       motor.shaft_angle,
                       static_cast<unsigned long>(focRateHz),
                       static_cast<unsigned long>(encoder.parityErrors()),
                       encoder.magnetMissing() ? 1 : 0);
                break;
            case 'D':
            {
                // Direct power-stage probe: no sensor feedback, just push a fixed
                // phase vector and watch whether the rotor moves at all.
                const uint16_t before = encoder.lastRaw();
                const float volts = (value > 0.1f) ? value : 3.0f;
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                printf("probe: %.1fV on phase A for 600ms (raw before=%u)\n", volts, before);

                motor.disable();
                vTaskDelay(pdMS_TO_TICKS(50));
                gpio_set_level(kPinNSleep, 1);
                const int levelForced = gpio_get_level(kPinNSleep);
                driver.enable();
                const int levelAfterEnable = gpio_get_level(kPinNSleep);
                printf("probe: nsleep forced=%d afterEnable=%d\n", levelForced, levelAfterEnable);

                for (int step = 0; step < 60; step++)
                {
                    driver.setPwm(volts, 0.0f, 0.0f);
                    vTaskDelay(pdMS_TO_TICKS(10));
                }
                printf("probe: duty=%.3f/%.3f/%.3f\n",
                       driver.dc_a, driver.dc_b, driver.dc_c);
                driver.setPwm(0.0f, 0.0f, 0.0f);
                vTaskDelay(pdMS_TO_TICKS(100));
                printf("probe: raw after=%u (delta signed=%d)\n",
                       static_cast<unsigned>(encoder.lastRaw()),
                       static_cast<int>(static_cast<int16_t>(encoder.lastRaw() - before)));
                loopPaused = false;
                break;
            }
            case 'S':
            {
                // Open-loop rotating field: guarantees motion if the power stage
                // and motor work at all, independent of the sensor.
                const uint16_t before = encoder.lastRaw();
                const float volts = (value > 0.1f) ? value : 2.0f;
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                motor.disable();
                vTaskDelay(pdMS_TO_TICKS(30));
                motor.enable();
                printf("sweep: %.1fV rotating field (raw before=%u)\n", volts, before);

                float angleEl = 0.0f;
                uint16_t mid = before;
                int32_t travel = 0;
                uint16_t prevRaw = before;
                for (int step = 0; step < 400; step++)
                {
                    motor.setPhaseVoltage(volts, 0.0f, angleEl);
                    angleEl += 0.08f;
                    if (angleEl > 6.2831853f)
                    {
                        angleEl -= 6.2831853f;
                    }
                    vTaskDelay(pdMS_TO_TICKS(8));

                    // The FOC loop is paused, so the sensor is ours to read here.
                    encoder.getSensorAngle();
                    const uint16_t nowRaw = encoder.lastRaw();
                    int32_t delta = static_cast<int16_t>(nowRaw - prevRaw);
                    travel += delta;
                    prevRaw = nowRaw;
                    if (step == 200)
                    {
                        mid = nowRaw;
                    }
                }
                motor.setPhaseVoltage(0.0f, 0.0f, 0.0f);
                vTaskDelay(pdMS_TO_TICKS(50));
                printf("sweep: mid=%u end=%u net travel=%ld counts (before=%u)\n",
                       static_cast<unsigned>(mid),
                       static_cast<unsigned>(prevRaw),
                       static_cast<long>(travel),
                       static_cast<unsigned>(before));
                loopPaused = false;
                break;
            }
            case 'R':
            {
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                for (int i = 0; i < 6; i++)
                {
                    uint16_t high = 0;
                    uint16_t low = 0;
                    encoder.readWords(high, low);
                    printf("spi: high=0x%04X low=0x%04X -> raw=%u\n",
                           high, low, static_cast<unsigned>(static_cast<uint16_t>(((high << 8) | low) >> 2)));
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
                loopPaused = false;
                break;
            }
            case 'W':
            {
                const float v = (value > 0.0f) ? value : 2.0f;
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                motor.enable();
                motor.setPhaseVoltage(v, 0.0f, 0.0f);
                vTaskDelay(pdMS_TO_TICKS(20));
                const uint32_t st0 = REG_READ(MCPWM_TIMER0_STATUS_REG(0));
                const uint32_t st1 = REG_READ(MCPWM_TIMER0_STATUS_REG(0));
                const uint32_t cmpA = REG_READ(MCPWM_GEN0_TSTMP_A_REG(0)) & 0xFFFF;
                const uint32_t cmpB = REG_READ(MCPWM_GEN1_TSTMP_A_REG(0)) & 0xFFFF;
                const uint32_t cmpC = REG_READ(MCPWM_GEN2_TSTMP_A_REG(0)) & 0xFFFF;
                printf("pwm: timer0=%lu then %lu | compare A=%lu B=%lu C=%lu | duty=%.3f/%.3f/%.3f\n",
                       static_cast<unsigned long>(st0 & 0xFFFF),
                       static_cast<unsigned long>(st1 & 0xFFFF),
                       static_cast<unsigned long>(cmpA),
                       static_cast<unsigned long>(cmpB),
                       static_cast<unsigned long>(cmpC),
                       driver.dc_a, driver.dc_b, driver.dc_c);
                loopPaused = false;
                break;
            }
            case 'P':
            {
                const int pin = (value > 0.0f) ? static_cast<int>(value) : 47;
                gpio_config_t cfg = {};
                cfg.pin_bit_mask = 1ULL << pin;
                cfg.mode = GPIO_MODE_INPUT_OUTPUT;
                cfg.pull_up_en = GPIO_PULLUP_DISABLE;
                cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
                cfg.intr_type = GPIO_INTR_DISABLE;
                const esp_err_t cfgErr = gpio_config(&cfg);
                gpio_set_level(static_cast<gpio_num_t>(pin), 1);
                esp_rom_delay_us(100);
                const int hi = gpio_get_level(static_cast<gpio_num_t>(pin));
                gpio_set_level(static_cast<gpio_num_t>(pin), 0);
                esp_rom_delay_us(100);
                const int lo = gpio_get_level(static_cast<gpio_num_t>(pin));
                printf("gpio %d: cfgErr=%d set1->read %d, set0->read %d\n", pin, cfgErr, hi, lo);
                break;
            }
            case 'L':
            {
                motor.enable();
                gpio_config_t cfg = {};
                cfg.pin_bit_mask = (1ULL << kPinNSleep) | (1ULL << kPinNFault);
                cfg.mode = GPIO_MODE_INPUT_OUTPUT;
                cfg.pull_up_en = GPIO_PULLUP_ENABLE;
                cfg.pull_up_en = GPIO_PULLUP_DISABLE;
                cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
                cfg.intr_type = GPIO_INTR_DISABLE;
                gpio_config(&cfg);
                esp_rom_delay_us(50);
                printf("drv: initialized=%d enabled=%d ulim=%.2f supply=%.2f nsleep=%d nfault=%d\n",
                       driver.initialized,
                       static_cast<int>(motor.enabled),
                       driver.voltage_limit,
                       driver.voltage_power_supply,
                       static_cast<int>(gpio_get_level(kPinNSleep)),
                       static_cast<int>(gpio_get_level(kPinNFault)));
                break;
            }
            case 'I':
            {
                loopPaused = true;
                vTaskDelay(pdMS_TO_TICKS(5));
                motor.disable();
                vTaskDelay(pdMS_TO_TICKS(50));
                const int result = motor.initFOC();
                printf("initFOC -> %d zero_elec=%.4f dir=%d\n",
                       result,
                       motor.zero_electric_angle,
                       static_cast<int>(motor.sensor_direction));
                loopPaused = false;
                break;
            }
            case 'r':
                printf("enc: raw=%u reads=%lu err=%lu magnet=%d | loops=%lu foc=%luHz\n",
                       static_cast<unsigned>(encoder.lastRaw()),
                       static_cast<unsigned long>(encoder.readCalls()),
                       static_cast<unsigned long>(encoder.parityErrors()),
                       encoder.magnetMissing() ? 1 : 0,
                       static_cast<unsigned long>(focLoopCount),
                       static_cast<unsigned long>(focRateHz));
                break;
            case 'F':
            {
                const int result = motor.initFOC();
                printf("initFOC -> %d zero_elec=%.4f dir=%d\n",
                       result,
                       motor.zero_electric_angle,
                       static_cast<int>(motor.sensor_direction));
                break;
            }
            case 'g':
                printf("loops=%lu sensor=%lu foc=%luHz\n",
                       static_cast<unsigned long>(focLoopCount),
                       static_cast<unsigned long>(sensorCalls),
                       static_cast<unsigned long>(focRateHz));
                break;
            case 'h':
                printf("e<0|1> v<rev/s> t<rad/s> x<deg> n<volts> p<> i<> k<> s h r F g\n");
                break;
            default:
                break;
        }
    }

    void consoleTask(void*)
    {
        char line[64];
        size_t length = 0;

        while (true)
        {
            uint8_t byte = 0;
            if (uart_read_bytes(UART_NUM_0, &byte, 1, pdMS_TO_TICKS(20)) == 1)
            {
                if (byte == '\r' || byte == '\n')
                {
                    if (length > 0)
                    {
                        line[length] = '\0';
                        handleLine(line);
                        length = 0;
                    }
                }
                else if (length < sizeof(line) - 2)
                {
                    line[length++] = static_cast<char>(byte);
                }
            }
        }
    }
}

extern "C" void app_main(void)
{
    Serial.begin(115200, UART_NUM_0, 43, 44);
    vTaskDelay(pdMS_TO_TICKS(200));

    ESP_LOGI(kTag, "ESP-IDF SimpleFOC port starting");

    if (encoder.begin() != ESP_OK)
    {
        ESP_LOGE(kTag, "encoder init failed");
        return;
    }
    motor.linkSensor(&encoder);

    driver.voltage_power_supply = kSupplyVoltage;
    driver.voltage_limit = kVoltageLimit;
    driver.pwm_frequency = 25000;
#if USE_LEDC_DRIVER
    const int driverResult = driver.init({0, 1, 2});
#else
    const int driverResult = driver.init(0);
#endif
    if (driverResult != 1)
    {
        ESP_LOGE(kTag, "driver init failed");
        return;
    }
    ESP_LOGI(kTag, "driver mode: %s", USE_LEDC_DRIVER ? "LEDC" : "MCPWM");
    motor.linkDriver(&driver);

    motor.foc_modulation = SpaceVectorPWM;
    motor.controller = MotionControlType::velocity;
    motor.torque_controller = TorqueControlType::voltage;

    motor.voltage_limit = kVoltageLimit;
    motor.velocity_limit = 30.0f;
    motor.PID_velocity.P = 0.5f;
    motor.PID_velocity.I = 2.0f;
    motor.PID_velocity.D = 0.0f;
    motor.PID_velocity.output_ramp = 1000.0f;
    motor.LPF_velocity.Tf = 0.01f;
    motor.P_angle.P = 8.0f;
    motor.P_angle.limit = 10.0f;

    motor.init();
    const int alignResult = motor.initFOC();
    ESP_LOGI(kTag, "initFOC -> %d, zero_elec=%.4f rad, dir=%d",
             alignResult,
             motor.zero_electric_angle,
             static_cast<int>(motor.sensor_direction));

    targetValue = 0.0f;

    xTaskCreatePinnedToCore(focTask, "foc", 8192, nullptr, 20, &focTaskHandle, 1);
    xTaskCreatePinnedToCore(consoleTask, "console", 4096, nullptr, 5, nullptr, 0);

    ESP_LOGI(kTag, "ready, type h for commands");
}
