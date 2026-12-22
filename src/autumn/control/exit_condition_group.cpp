#include "autumn/control/exit_condition_group.hpp"

namespace autumn {

bool ExitConditionGroup::update(const std::vector<double>& errors, Time deltaTime) {
    bool allMet = !conditions_.empty();
    for (std::size_t i = 0; i < conditions_.size(); ++i) {
        const double error = i < errors.size() ? errors[i] : 0.0;
        conditions_[i]->update(error, deltaTime);
        allMet = allMet && conditions_[i]->getExit();
    }
    return allMet;
}

bool ExitConditionGroup::getExit() const {
    if (conditions_.empty()) {
        return false;
    }
    for (ExitCondition* condition : conditions_) {
        if (!condition->getExit()) {
            return false;
        }
    }
    return true;
}

void ExitConditionGroup::reset() {
    for (ExitCondition* condition : conditions_) {
        condition->reset();
    }
}

} // namespace autumn