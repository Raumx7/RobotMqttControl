#pragma once

#include <cstdint>

// Sensor data max limits
namespace env_limits {
    namespace detail {
        // tvoc
        inline constexpr uint16_t tvoc_good_max = 250;
        inline constexpr uint16_t tvoc_fair_max = 1000;

        // eco2
        inline constexpr uint16_t eco2_good_max = 1000;
        inline constexpr uint16_t eco2_fair_max = 2000;

        // Temperature
        inline constexpr float temp_critical_low = 5.0f;
        inline constexpr float temp_fair_low     = 18.0f;
        inline constexpr float temp_good_max     = 24.0f;
        inline constexpr float temp_fair_high    = 28.0f;

        // Humidity
        inline constexpr float hum_critical_low = 40.0f;
        inline constexpr float hum_fair_low     = 55.0f;
        inline constexpr float hum_good_max     = 65.0f;
        inline constexpr float hum_fair_high    = 80.0f;
    }

    // tvoc critical
    inline bool tvoc_is_critical(uint16_t tvoc) {
        return tvoc > detail::tvoc_fair_max;
    }

    // tvoc fair
    inline bool tvoc_is_fair(uint16_t tvoc) {
        return tvoc > detail::tvoc_good_max && tvoc <= detail::tvoc_fair_max;
    }

    // tvoc good
    inline bool tvoc_is_good(uint16_t tvoc) {
        return !(tvoc_is_critical(tvoc) || tvoc_is_fair(tvoc));
    }

    // eco2 critical
    inline bool eco2_is_critical(uint16_t eco2) {
        return eco2 > detail::eco2_fair_max;
    }

    // eco2 fair
    inline bool eco2_is_fair(uint16_t eco2) {
        return eco2 > detail::eco2_good_max && eco2 <= detail::eco2_fair_max;
    }

    // eco2 good
    inline bool eco2_is_good(uint16_t eco2) {
        return !(eco2_is_critical(eco2) || eco2_is_fair(eco2));
    }

    // temp critical
    inline bool temp_is_critical(float temp) {
        return temp <= detail::temp_critical_low || temp >= detail::temp_fair_high;
    }

    // temp fair
    inline bool temp_is_fair(float temp) {
        return (temp > detail::temp_critical_low && temp < detail::temp_fair_low) ||
                (temp > detail::temp_good_max && temp < detail::temp_fair_high);
    }

    // temp good
    inline bool temp_is_good(float temp) {
        return !(temp_is_critical(temp) || temp_is_fair(temp));
    }

    // hum critical
    inline bool hum_is_critical(float hum) {
        return hum <= detail::hum_critical_low || hum >= detail::hum_fair_high;
    }

    // hum fair
    inline bool hum_is_fair(float hum) {
        return (hum > detail::hum_critical_low && hum < detail::hum_fair_low) ||
                (hum > detail::hum_good_max && hum < detail::hum_fair_high);
    }

    // hum good
    inline bool hum_is_good(float hum) {
        return !(hum_is_critical(hum) || hum_is_fair(hum));
    }
}
