#include "doctest.h"

#include "autumn/chassis/chassis.hpp"
#include "autumn/control/pid.hpp"

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif

TEST_CASE("OdomSensorSet and controllerSettingsFrom still compile") {
    autumn::OdomSensorSet sensors{};
    CHECK(sensors.vertical1 == nullptr);
    CHECK(sensors.imu == nullptr);

    const autumn::PID pid(1.0, 0.0, 0.1);
    const autumn::ControllerSettings settings = autumn::controllerSettingsFrom(pid, 2.0);
    CHECK(settings.kP == doctest::Approx(1.0));
    CHECK(settings.kD == doctest::Approx(0.1));
    CHECK(settings.slew == doctest::Approx(2.0));
}

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
