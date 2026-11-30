#include "LedRGB.h"

LedRGB::LedRGB(uint8_t pin_r, uint8_t pin_g, uint8_t pin_b, LedType led_type, uint16_t pwm_frec_hz)
    : pin_r_(pin_r), pin_g_(pin_g), pin_b_(pin_b), led_type_(led_type), pwm_frec_hz_(pwm_frec_hz)
{
}

bool LedRGB::begin() {
    const bool init =
    ledcAttach(pin_r_, pwm_frec_hz_, PWM_RESOLUTION) &&
    ledcAttach(pin_g_, pwm_frec_hz_, PWM_RESOLUTION) &&
    ledcAttach(pin_b_, pwm_frec_hz_, PWM_RESOLUTION);

    return init;
}

void LedRGB::set_color(Color color, uint8_t pwm) {
    switch (color) {
        case Color::Red:        set_RGB(pwm, 0, 0);     break;
        case Color::Green:      set_RGB(0, pwm, 0);     break;
        case Color::Blue:       set_RGB(0, 0, pwm);     break;
        case Color::Yellow:     set_RGB(pwm, pwm, 0);   break;
        case Color::Magenta:    set_RGB(pwm, 0, pwm);   break;
        case Color::Cyan:       set_RGB(0, pwm, pwm);   break;
        default:                set_RGB(pwm, pwm, pwm); break;
    }
}

void LedRGB::set_RGB(uint8_t r, uint8_t g, uint8_t b) {
    if (led_type_ == LedType::CommonAnode) {
        r = PWM_MAX - r;
        g = PWM_MAX - g;
        b = PWM_MAX - b;
    }

    ledcWrite(pin_r_, r);
    ledcWrite(pin_g_, g);
    ledcWrite(pin_b_, b);
}
