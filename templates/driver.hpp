#pragma once

#include "autumn/chassis/chassis.hpp"
#include "config.hpp"

#include "pros/misc.hpp"
#include "pros/rtos.hpp"

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

class TemplateDriver {
public:
    TemplateDriver(TemplateConfig& config, autumn::Chassis& chassis) : config_(config), chassis_(chassis) {
        registerTask([this] {
            while (true) {
                (void)config_;
                delayLoop();
            }
        });
    }

    void run() {
        while (true) {
            const int forward = config_.controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            const int turn = config_.controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
            chassis_.arcade(forward, turn);
            delayLoop();
        }
    }

    void onStart() {}
    void onEnd() {}

    const std::vector<std::function<void()>>& tasks() const { return tasks_; }

private:
    void registerTask(std::function<void()> task) { tasks_.push_back(std::move(task)); }

    void delayLoop(std::uint32_t delayMs = 10) const { pros::delay(delayMs); }

    TemplateConfig& config_;
    autumn::Chassis& chassis_;
    std::vector<std::function<void()>> tasks_;
};