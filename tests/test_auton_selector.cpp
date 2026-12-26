#include "doctest.h"

#include "autumn/ui/auton_selector.hpp"

#include "liblvgl/lvgl.h"
#include "pros/misc.hpp"

#include <string>

namespace {

struct LvglStubCleanup {
    ~LvglStubCleanup() { lvglStubReleaseAll(); }
};

} // namespace

TEST_CASE("AutonSelector runSelected guards invalid index") {
    autumn::AutonSelector selector;
    int calls = 0;
    selector.addAutons("only", [&] { ++calls; });

    selector.runSelected(-1);
    selector.runSelected(1);
    CHECK(calls == 0);

    selector.runSelected(0);
    CHECK(calls == 1);
}

TEST_CASE("AutonSelector addAutons after showLvglMenu grows list") {
    LvglStubCleanup lvglCleanup;
    autumn::AutonSelector selector;
    selector.addAutons("first", [] {});
    selector.showLvglMenu();
    CHECK(selector.autonCount() == 1);

    selector.addAutons("second", [] {});
    CHECK(selector.autonCount() == 2);
}

TEST_CASE("AutonSelector setSelectedIndex and selectedName") {
    autumn::AutonSelector selector;
    selector.addAutons("alpha", [] {});
    selector.addAutons("beta", [] {});
    selector.setSelectedIndex(1);
    CHECK(selector.selectedIndex() == 1);
    CHECK(selector.selectedName() == "beta");
    selector.setSelectedIndex(99);
    CHECK(selector.selectedIndex() == 1);
}

TEST_CASE("AutonSelector pollDisabled cycles with controller arrows") {
    autumn::AutonSelector selector;
    selector.addAutons("a", [] {});
    selector.addAutons("b", [] {});
    selector.addAutons("c", [] {});
    selector.setSelectedIndex(1);

    pros::Controller controller{pros::E_CONTROLLER_MASTER};
    controller.stubPressDigital(pros::E_CONTROLLER_DIGITAL_RIGHT);
    selector.pollDisabled(controller);
    CHECK(selector.selectedIndex() == 2);

    controller.stubPressDigital(pros::E_CONTROLLER_DIGITAL_LEFT);
    selector.pollDisabled(controller);
    CHECK(selector.selectedIndex() == 1);
    controller.stubPressDigital(pros::E_CONTROLLER_DIGITAL_LEFT);
    selector.pollDisabled(controller);
    CHECK(selector.selectedIndex() == 0);
}