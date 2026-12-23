#include "support.hpp"
#include "doctest.h"

#include "autumn/chassis/chassis.hpp"
#include "autumn/chassis/tank_drivetrain.hpp"
#include "autumn/control/feedforward.hpp"
#include "autumn/control/pid.hpp"
#include "autumn/localization/odometry.hpp"
#include "autumn/motion/follow.hpp"
#include "autumn/motion/path.hpp"

#include "pros/motor_group.hpp"
#include "pros/screen.hpp"

#include <cmath>
#include <string>

using namespace autumn;
using autumn::test::DiffDriveSim;
using autumn::test::simPose;

namespace {

struct ProfiledLoop {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    TankDrivetrain tank{left, right, 10.5, 4.0};
    DiffDriveSim sim;
    Feedforward feedforward{180.0, 20.0, 400.0};
    PID leftVel{8.0, 0.0, 0.0, 0.0, false};
    PID rightVel{8.0, 0.0, 0.0, 0.0, false};
    MotionSettings settings;
    autumn::test::PlantHook hook;

    ProfiledLoop() : hook(sim) {
        sim.tauSec = 0.03;
        sim.bindDrive(&left, &right);
        tank.setVelocityGains(leftVel, rightVel, feedforward);
        settings.poseGetter = [this] { return simPose(sim); };
        settings.leftMotors = &left;
        settings.rightMotors = &right;
        settings.drivetrain = &tank;
        settings.trackWidth = 10.5_in;
        settings.wheelDiameter = 4_in;
        settings.driveFeedforward = &feedforward;
        settings.leftVelocityPid = &leftVel;
        settings.rightVelocityPid = &rightVel;
        settings.profiledVelocityDriveReady = true;
        settings.profileMaxSpeedIps = 36.0;
        settings.profileMaxAccelIps2 = 80.0;
        settings.maxVoltage = 12000.0;
        settings.lateralSlew = 1.0e9;
        settings.angularSlew = 1.0e9;
    }
};

asset assetFrom(std::string& body) {
    return asset{reinterpret_cast<std::uint8_t*>(body.data()), body.size()};
}

std::string straightPath() { return "0, 0, 80\n0, 36, 80\nendData\n"; }

std::string cornerPath() { return "0, 0, 100\n0, 24, 100\n24, 24, 100\nendData\n"; }

} // namespace

TEST_CASE("default follow keeps column 3 as a 0-127 command") {
    std::string body = "0, 0, 80\n0, 24, 80\nendData\n";
    asset path = assetFrom(body);
    const ParsedPath parsed = parsePathAsset(path);
    CHECK(parsed.column3Unit == PathColumn3Unit::Raw);
    CHECK(parsed.knots[0].column3 == doctest::Approx(80.0));

    ParsedPath tagged = parsed;
    setPathColumn3Unit(tagged, PathColumn3Unit::Command0127);
    const PlannedPath planned = plannedPathFromPolyline(waypointsFromParsed(tagged));
    CHECK(planned.samples.size() == parsed.knots.size());
    CHECK(planned.samples[0].curvature == doctest::Approx(0.0));
    const std::vector<double> commands = pursuitCommandsFromParsed(tagged, planned);
    CHECK(commands[0] == doctest::Approx(80.0));
}

TEST_CASE("curvature speed cap applies only after resample fills kappa") {
    std::vector<PathWaypoint> knots{PathWaypoint{0.0, 0.0, 1.0}, PathWaypoint{0.0, 24.0, 1.0},
                                    PathWaypoint{24.0, 24.0, 1.0}};
    const PlannedPath raw = plannedPathFromPolyline(knots);
    const PlannedPath resampled = plannedPathFromPolylineResampled(knots);
    const std::vector<double> rawSpeeds = planPathSpeeds(raw, 60.0, 120.0, 120.0, 0.0, 0.0, false);
    const std::vector<double> resampledSpeeds = planPathSpeeds(resampled, 60.0, 120.0, 120.0, 0.0, 0.0, false);

    CHECK(raw.samples[1].curvature == doctest::Approx(0.0));
    CHECK(rawSpeeds[1] == doctest::Approx(60.0).epsilon(1e-6));

    double minResampled = 60.0;
    bool kappaFilled = false;
    for (std::size_t i = 0; i < resampled.samples.size(); ++i) {
        if (std::abs(resampled.samples[i].curvature) > 1e-4) {
            kappaFilled = true;
            minResampled = std::min(minResampled, resampledSpeeds[i]);
        }
    }
    CHECK(kappaFilled);
    CHECK(minResampled < 60.0);
}

TEST_CASE("pursuit heading-error scale slows when the nose is off the path") {
    CHECK(pursuitHeadingSpeedScale(0.0) == doctest::Approx(1.0));
    CHECK(pursuitHeadingSpeedScale(60.0) < pursuitHeadingSpeedScale(0.0));
    CHECK(pursuitHeadingSpeedScale(90.0) == doctest::Approx(0.15));
    CHECK(pursuitHeadingSpeedScale(180.0) == doctest::Approx(0.15));
}

TEST_CASE("default follow applies the pursuit heading-error speed scale") {
    auto firstVoltage = [](double headingDeg) {
        pros::testing::resetClock();
        setMotionCancelled(false);
        pros::MotorGroup left{1};
        pros::MotorGroup right{2};
        TankDrivetrain tank{left, right, 10.5, 4.0};
        DiffDriveSim sim;
        sim.tauSec = 0.03;
        sim.bindDrive(&left, &right);
        sim.setPose(0.0, 0.0, headingDeg);
        MotionSettings settings;
        settings.poseGetter = [&] { return simPose(sim); };
        settings.leftMotors = &left;
        settings.rightMotors = &right;
        settings.drivetrain = &tank;
        settings.trackWidth = 10.5_in;
        settings.maxVoltage = 12000.0;
        settings.lateralSlew = 1.0e9;
        settings.angularSlew = 1.0e9;
        std::string body = "0, 0, 80\n0, 24, 80\nendData\n";
        int peakForward = 0;
        pros::testing::setDelayHook([&](std::uint32_t milliseconds) {
            sim.step(milliseconds);
            const int forward = std::abs(left.commandedVoltage() + right.commandedVoltage()) / 2;
            peakForward = std::max(peakForward, forward);
        });
        follow(assetFrom(body), 8_in, 80_ms, false, {}, settings);
        pros::testing::setDelayHook(nullptr);
        return peakForward;
    };

    const int aligned = firstVoltage(0.0);
    const int skewed = firstVoltage(70.0);
    CHECK(aligned > 0);
    CHECK(skewed > 0);
    CHECK(skewed < aligned);
}

TEST_CASE("followPath fails loud when the velocity loop is not ready") {
    pros::testing::resetClock();
    pros::screen::clearLastText();
    setMotionCancelled(false);
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    TankDrivetrain tank{left, right, 10.5, 4.0};
    MotionSettings settings;
    settings.poseGetter = [] { return Pose(0.0, 0.0, 0.0); };
    settings.leftMotors = &left;
    settings.rightMotors = &right;
    settings.drivetrain = &tank;
    std::string body = straightPath();
    followPath(assetFrom(body), 200_ms, false, {}, settings);
    CHECK(pros::screen::lastText() == "E005");
}

TEST_CASE("followPath pursuit polyline reaches the end of a straight path") {
    ProfiledLoop rig;
    std::string body = straightPath();
    PathFollowParams params;
    params.geometry = PathGeometry::Polyline;
    params.tracker = PathTracker::Pursuit;
    followPath(assetFrom(body), 4000_ms, false, params, rig.settings);
    CHECK(rig.sim.y() > 28.0);
    CHECK(std::abs(rig.sim.x()) < 6.0);
}

TEST_CASE("followPath pursuit Catmull-Rom tracks a corner") {
    ProfiledLoop rig;
    std::string body = cornerPath();
    PathFollowParams params;
    params.geometry = PathGeometry::CatmullRom;
    params.tracker = PathTracker::Pursuit;
    params.lookahead = 8_in;
    followPath(assetFrom(body), 5000_ms, false, params, rig.settings);
    CHECK(std::hypot(rig.sim.x() - 24.0, rig.sim.y() - 24.0) < 8.0);
}

TEST_CASE("followPath RAMSETE Catmull-Rom tracks a corner") {
    ProfiledLoop rig;
    std::string body = cornerPath();
    PathFollowParams params;
    params.geometry = PathGeometry::CatmullRom;
    params.tracker = PathTracker::Ramsete;
    followPath(assetFrom(body), 5000_ms, false, params, rig.settings);
    CHECK(std::hypot(rig.sim.x() - 24.0, rig.sim.y() - 24.0) < 8.0);
}

TEST_CASE("followPath RAMSETE resampled polyline tracks a corner") {
    ProfiledLoop rig;
    std::string body = cornerPath();
    PathFollowParams params;
    params.geometry = PathGeometry::Polyline;
    params.tracker = PathTracker::Ramsete;
    followPath(assetFrom(body), 5000_ms, false, params, rig.settings);
    CHECK(std::hypot(rig.sim.x() - 24.0, rig.sim.y() - 24.0) < 8.0);
}

TEST_CASE("Chassis followPath runs through the facade after setProfiledDrive") {
    pros::testing::resetClock();
    pros::testing::setDelayHook(nullptr);
    setMotionCancelled(false);
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    pros::Imu imu{3};
    pros::Rotation vertical{4};
    DiffDriveSim sim;
    TrackingWheel verticalWheel{&vertical, 2.75_in, 0_in};
    sim.tauSec = 0.03;
    sim.bindDrive(&left, &right);
    sim.bindImu(&imu);
    sim.bindVertical(&vertical, 2.75, 0.0);
    sim.setPose(0.0, 0.0, 0.0);
    OdomConfig config;
    config.imu = &imu;
    config.verticalWheel = &verticalWheel;
    config.trackWidth = 10.5_in;
    Odometry odometry(config);
    odometry.update();
    Chassis chassis(Drivetrain{&left, &right, 10.5, 4.0, 2.0}, ControllerSettings{10.0, 0.0, 0.03},
                    ControllerSettings{3.0, 0.0, 0.2}, OdomSensorSet{}, odometry);
    chassis.setProfiledDrive(Feedforward(180.0, 20.0, 400.0), PID(8.0, 0.0, 0.0, 0.0, false),
                             PID(8.0, 0.0, 0.0, 0.0, false));

    std::string body = straightPath();
    PathFollowParams params;
    params.geometry = PathGeometry::Polyline;
    params.tracker = PathTracker::Pursuit;
    pros::testing::setDelayHook([&](std::uint32_t milliseconds) {
        sim.step(milliseconds);
        odometry.update();
    });
    chassis.followPath(assetFrom(body), 4000, false, params, false);
    pros::testing::setDelayHook(nullptr);
    CHECK(sim.y() > 28.0);
}
