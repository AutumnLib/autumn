#include "doctest.h"

#include "autumn/control/exit_condition_group.hpp"

using namespace autumn;

TEST_CASE("ExitConditionGroup requires every member to exit") {
    LateralExitCondition lateral(1_in, 50_ms);
    AngularExitCondition angular(5_deg, 50_ms);
    ExitConditionGroup group;
    group.add(lateral.raw());
    group.add(angular.raw());

    CHECK_FALSE(group.update({2.0, 10.0}));
    CHECK_FALSE(group.getExit());
    CHECK_FALSE(group.update({0.5, 10.0}, 20_ms));
    CHECK_FALSE(group.update({0.5, 10.0}, 20_ms));
    CHECK_FALSE(group.getExit());
    CHECK_FALSE(group.update({0.5, 2.0}, 20_ms));
    CHECK_FALSE(group.getExit());
    CHECK(group.update({0.5, 2.0}, 30_ms));
    CHECK(group.getExit());
}