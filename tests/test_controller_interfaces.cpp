#include "support.hpp"
#include "doctest.h"

#include "autumn/chassis/chassis.hpp"
#include "autumn/control/controller.hpp"
#include "autumn/control/iscalar_controller.hpp"
#include "autumn/localization/ipose_source.hpp"
#include "autumn/motion/motion_fields.hpp"

#include "pros/motor_group.hpp"

#include <memory>

using namespace autumn;

namespace {

class RecordingPoseSource : public IPoseSource {
public:
    std::optional<PoseObservation> latest() override {
        if (!hasReading_) {
            return std::nullopt;
        }
        return observation_;
    }

    void setObservation(PoseObservation observation) {
        hasReading_ = true;
        observation_ = observation;
    }

    void clear() { hasReading_ = false; }

private:
    bool hasReading_ = false;
    PoseObservation observation_{};
};

} // namespace

TEST_CASE("PidController implements IScalarController") {
    PidController controller(PID(2.0, 0.0, 0.0, 0.0, false));
    IScalarController& scalar = controller;
    CHECK(scalar.calculate(5.0) == doctest::Approx(10.0));
    scalar.reset();
}

TEST_CASE("IPoseSource latest is empty until a reading exists") {
    RecordingPoseSource source;
    CHECK_FALSE(source.latest().has_value());
    PoseObservation observation{};
    observation.pose.x = 12.0f;
    observation.timestampMs = 42;
    source.setObservation(observation);
    const std::optional<PoseObservation> reading = source.latest();
    REQUIRE(reading.has_value());
    CHECK(reading->pose.x == doctest::Approx(12.0f));
    CHECK(reading->timestampMs == 42);
}

TEST_CASE("Chassis LemLib constructor and MotionFields injection both build") {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    Odometry odometry(OdomConfig{});
    Chassis lemlibStyle(Drivetrain{&left, &right, 10.5, 4.0, 2.0}, ControllerSettings{10, 0, 0.03}, ControllerSettings{3, 0, 0.2},
                        OdomSensorSet{}, odometry);
    CHECK(lemlibStyle.settings().maxVoltage == doctest::Approx(12000.0));

    MotionFields fields = makeDefaultMotionFields(Drivetrain{&left, &right, 10.5, 4.0, 2.0}, ControllerSettings{1, 0, 0},
                                                   ControllerSettings{1, 0, 0});
    fields.odometry = std::make_unique<Odometry>(OdomConfig{});
    fields.settings.leftMotors = &left;
    fields.settings.rightMotors = &right;
    fields.settings.trackWidth = 10.5_in;
    Chassis injected(std::move(fields));
    CHECK(injected.lateralPid().kP() == doctest::Approx(1.0));
}