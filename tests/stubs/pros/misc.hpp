#pragma once

#include <array>
#include <cstdint>

#include "pros/misc.h"

namespace pros::competition {

inline bool& disabledFlag() {
    static bool disabled = false;
    return disabled;
}

inline bool is_disabled() { return disabledFlag(); }

} // namespace pros::competition

namespace pros::usd {

inline std::int32_t& sdInstalledFlag() {
    static std::int32_t installed = 0;
    return installed;
}

inline std::int32_t is_installed() { return sdInstalledFlag(); }

} // namespace pros::usd

namespace pros {

class Controller {
public:
    explicit Controller(controller_id_e_t) {}

    std::int32_t get_digital_new_press(std::uint8_t button) {
        if (button >= digitalPressQueue_.size()) {
            return 0;
        }
        const std::int32_t pressed = digitalPressQueue_[button];
        digitalPressQueue_[button] = 0;
        return pressed;
    }

    void stubPressDigital(std::uint8_t button) {
        if (button < digitalPressQueue_.size()) {
            digitalPressQueue_[button] = 1;
        }
    }

private:
    std::array<std::int32_t, 32> digitalPressQueue_{};
};

} // namespace pros