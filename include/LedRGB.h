#pragma once

#include <Arduino.h>

// Led RGB electrical connection type
enum class LedType : uint8_t {
    CommonAnode,
    CommonCathode
};

// Popular color types
enum class Color : uint8_t {
    Red,
    Green,
    Blue,
    Yellow,
    Magenta,
    Cyan,
    White
};

class LedRGB {
private:
    static constexpr uint8_t PWM_MAX = 255;         // Max pwm
    static constexpr uint8_t PWM_RESOLUTION = 8;    // PWM Resolution
public:
    // Constructor
    LedRGB(uint8_t pin_r, uint8_t pin_g, uint8_t pin_b, LedType led_type, uint16_t pwm_frec_hz = 5000);

    // Configures pins
    bool begin();

    // Sets a popular color defined in the color enum
    void set_color(Color color, uint8_t pwm = PWM_MAX);

    // Sets RGB intensity (0-255 per channel)
    void set_RGB(uint8_t r, uint8_t g, uint8_t b);

private:
    // Pins
    uint8_t pin_r_;
    uint8_t pin_g_;
    uint8_t pin_b_;

    // Electric connection type
    LedType led_type_;

    // Frecuency (Hz)
    uint16_t pwm_frec_hz_;
};
