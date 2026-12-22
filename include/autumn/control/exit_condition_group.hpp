#pragma once

#include "autumn/control/exit_condition.hpp"
#include "autumn/util/units.hpp"

#include <vector>

namespace autumn {

class ExitConditionGroup {
public:
    void add(ExitCondition& condition) { conditions_.push_back(&condition); }

    bool update(const std::vector<double>& errors, Time deltaTime = 10_ms);
    bool getExit() const;
    void reset();

private:
    std::vector<ExitCondition*> conditions_;
};

class LateralExitCondition {
public:
    LateralExitCondition(Length tolerance, Time holdTime)
        : condition_(to_inches(tolerance), holdTime) {}

    bool update(Length error, Time deltaTime = 10_ms) { return condition_.update(std::abs(to_inches(error)), deltaTime); }
    bool getExit() const { return condition_.getExit(); }
    void reset() { condition_.reset(); }
    ExitCondition& raw() { return condition_; }

private:
    ExitCondition condition_;
};

class AngularExitCondition {
public:
    AngularExitCondition(Angle tolerance, Time holdTime)
        : condition_(std::abs(to_degrees(tolerance)), holdTime) {}

    bool update(Angle error, Time deltaTime = 10_ms) {
        return condition_.update(std::abs(to_degrees(error)), deltaTime);
    }
    bool getExit() const { return condition_.getExit(); }
    void reset() { condition_.reset(); }
    ExitCondition& raw() { return condition_; }

private:
    ExitCondition condition_;
};

} // namespace autumn