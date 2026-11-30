#include "PassiveBuzzer.h"

PassiveBuzzer::PassiveBuzzer(uint8_t pin, uint32_t frequency_hz)
    : pin_(pin), frequency_hz_(frequency_hz)
{
}

bool PassiveBuzzer::begin() {
    if (!ledcAttach(pin_, frequency_hz_, PWM_RESOLUTION)) {
        return false;
    }

    // Ensure buzzer starts silent
    ledcWriteTone(pin_, 0);

    is_on_ = false;
    pulse_active_ = false;

    return true;
}

void PassiveBuzzer::on() {
    pulse_active_ = false;

    if (ledcWriteTone(pin_, frequency_hz_) != 0) {
        is_on_ = true;
    }
}

void PassiveBuzzer::on(uint32_t frequency_hz) {
    if (set_frequency(frequency_hz)) {
        on();
    }
}

void PassiveBuzzer::off() {
    pulse_active_ = false;

    ledcWriteTone(pin_, 0);

    is_on_ = false;
}

bool PassiveBuzzer::set_frequency(uint32_t frequency_hz) {
    if (ledcWriteTone(pin_, frequency_hz) == 0) {
        return false;
    }

    frequency_hz_ = frequency_hz;
    is_on_ = true;

    return true;
}

void PassiveBuzzer::pulse(uint32_t duration_ms) {
    pulse(frequency_hz_, duration_ms);
}

void PassiveBuzzer::pulse(uint32_t frequency_hz, uint32_t duration_ms) {
    if (duration_ms == 0) {
        off();
        return;
    }

    if (!set_frequency(frequency_hz)) {
        return;
    }

    pulse_start_ms_ = millis();
    pulse_duration_ms_ = duration_ms;

    pulse_active_ = true;
}

void PassiveBuzzer::update() {
    if (!pulse_active_) {
        return;
    }

    if (static_cast<uint32_t>(millis() - pulse_start_ms_) >= pulse_duration_ms_) {
        off();
    }
}

bool PassiveBuzzer::is_on() const {
    return is_on_;
}

uint32_t PassiveBuzzer::get_frequency() const {
    return frequency_hz_;
}
