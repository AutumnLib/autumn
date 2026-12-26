#include "doctest.h"

#include "autumn/ui/auton_selector.hpp"

#include "liblvgl/lvgl.h"
#include "pros/misc.hpp"

#include <filesystem>
#include <fstream>
#include <string>

namespace {

constexpr const char* kHostSdPath = "autumn_host_auton.txt";

struct LvglStubCleanup {
    ~LvglStubCleanup() { lvglStubReleaseAll(); }
};

struct SdHostCleanup {
    SdHostCleanup() {
        std::error_code ec;
        std::filesystem::remove_all(kHostSdPath, ec);
        pros::usd::sdInstalledFlag() = 1;
    }
    ~SdHostCleanup() {
        std::error_code ec;
        std::filesystem::remove_all(kHostSdPath, ec);
        pros::usd::sdInstalledFlag() = 0;
    }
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
    REQUIRE(lvglStubButtons().size() == 1);
    CHECK(lvglStubButtons()[0].name == "first");

    selector.addAutons("second", [] {});
    CHECK(selector.autonCount() == 2);
    REQUIRE(lvglStubButtons().size() == 2);
    CHECK(lvglStubButtons()[1].name == "second");
}

TEST_CASE("AutonSelector LVGL click sets selected index") {
    LvglStubCleanup lvglCleanup;
    autumn::AutonSelector selector;
    selector.addAutons("first", [] {});
    selector.addAutons("second", [] {});
    selector.showLvglMenu();
    CHECK(selector.selectedIndex() == 0);

    REQUIRE(lvglStubClickButton(1));
    CHECK(selector.selectedIndex() == 1);
    CHECK(selector.selectedName() == "second");
}

TEST_CASE("AutonSelector SD persist and restore keeps names with spaces") {
    LvglStubCleanup lvglCleanup;
    SdHostCleanup sdCleanup;

    {
        autumn::AutonSelector writer;
        writer.addAutons("Red left", [] {});
        writer.addAutons("Blue right", [] {});
        writer.showLvglMenu();
        writer.setSelectedIndex(1);
        writer.setSelectedIndex(0);
        CHECK(writer.selectedName() == "Red left");
    }

    std::ifstream in(kHostSdPath);
    REQUIRE(in);
    std::string saved;
    std::getline(in, saved);
    CHECK(saved == "Red left");

    autumn::AutonSelector reader;
    reader.addAutons("Red left", [] {});
    reader.addAutons("Blue right", [] {});
    reader.showLvglMenu();
    CHECK(reader.selectedIndex() == 0);
    CHECK(reader.selectedName() == "Red left");
}

TEST_CASE("AutonSelector SD restore of a later name with a space") {
    LvglStubCleanup lvglCleanup;
    SdHostCleanup sdCleanup;

    {
        autumn::AutonSelector writer;
        writer.addAutons("Red left", [] {});
        writer.addAutons("Blue right", [] {});
        writer.showLvglMenu();
        writer.setSelectedIndex(1);
        CHECK(writer.selectedName() == "Blue right");
    }

    autumn::AutonSelector reader;
    reader.addAutons("Red left", [] {});
    reader.addAutons("Blue right", [] {});
    reader.showLvglMenu();
    CHECK(reader.selectedIndex() == 1);
    CHECK(reader.selectedName() == "Blue right");
}

TEST_CASE("AutonSelector SD failed open leaves the default selection") {
    LvglStubCleanup lvglCleanup;
    SdHostCleanup sdCleanup;
    REQUIRE(std::filesystem::create_directory(kHostSdPath));

    autumn::AutonSelector selector;
    selector.addAutons("Red left", [] {});
    selector.addAutons("Blue right", [] {});
    selector.showLvglMenu();
    CHECK(selector.selectedIndex() == 0);

    selector.setSelectedIndex(1);
    CHECK(selector.selectedIndex() == 1);
}

TEST_CASE("AutonSelector addRoutine still registers a route") {
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
    autumn::AutonSelector selector;
    int calls = 0;
    selector.addRoutine("legacy", [&] { ++calls; });
    CHECK(selector.autonCount() == 1);
    CHECK(selector.selectedName() == "legacy");
    selector.runSelected(0);
    CHECK(calls == 1);
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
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