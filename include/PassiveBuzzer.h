#pragma once

#include <Arduino.h>

class PassiveBuzzer {
public:
    // Constructor
    explicit PassiveBuzzer(uint8_t pin, uint32_t frequency_hz = 2000);

    // Configures LEDC
    bool begin();

    // Starts sound at the configured frequency
    void on();

    // Starts sound at a specific frequency
    void on(uint32_t frequency_hz);

    // Stops sound
    void off();

    // Changes the sound frequency
    bool set_frequency(uint32_t frequency_hz);

    // Generates a non-blocking sound pulse
    void pulse(uint32_t duration_ms);

    // Generates a pulse at a specific frequency
    void pulse(uint32_t frequency_hz, uint32_t duration_ms);

    // Updates pulse state
    void update();

    // Returns current state
    bool is_on() const;

    // Returns current frequency
    uint32_t get_frequency() const;

private:
    static constexpr uint8_t PWM_RESOLUTION = 8;

    uint8_t pin_;
    uint32_t frequency_hz_;

    bool is_on_ = false;
    bool pulse_active_ = false;

    uint32_t pulse_start_ms_ = 0;
    uint32_t pulse_duration_ms_ = 0;
};
