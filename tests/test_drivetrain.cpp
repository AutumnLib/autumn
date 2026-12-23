#include "support.hpp"
#include "support/fake_holonomic_drivetrain.hpp"
#include "doctest.h"

#include "autumn/chassis/tank_drivetrain.hpp"
#include "autumn/motion/motion_common.hpp"

#include "pros/motor_group.hpp"

using namespace autumn;

TEST_CASE("FakeHolonomicDrivetrain records strafe on setVelocity") {
    autumn::test::FakeHolonomicDrivetrain drive;
    drive.setVelocity(ChassisVelocityCommand{1.0, 3.5, -0.2});
    CHECK(drive.lastVelocity().vxIps == doctest::Approx(1.0));
    CHECK(drive.lastVelocity().vyIps == doctest::Approx(3.5));
    CHECK(drive.lastVelocity().omegaRadps == doctest::Approx(-0.2));
}

TEST_CASE("TankDrivetrain setVoltage matches driveScaled at full scale") {
    pros::MotorGroup leftA{1};
    pros::MotorGroup rightA{2};
    pros::MotorGroup leftB{3};
    pros::MotorGroup rightB{4};

    const double lateral = 6000.0;
    const double angular = 3000.0;
    const double limit = 12000.0;

    driveScaled(leftA, rightA, lateral, angular, limit);

    TankDrivetrain tank(leftB, rightB, 10.5, 4.0, 1.0, limit);
    tank.setVoltage(ChassisVoltageCommand{lateral, 0.0, angular});

    CHECK(leftB.commandedVoltage() == leftA.commandedVoltage());
    CHECK(rightB.commandedVoltage() == rightA.commandedVoltage());
}

TEST_CASE("TankDrivetrain ignores strafe in setVoltage") {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    TankDrivetrain tank(left, right, 10.5);

    tank.setVoltage(ChassisVoltageCommand{4000.0, 9000.0, 1000.0});
    pros::MotorGroup leftRef{3};
    pros::MotorGroup rightRef{4};
    driveScaled(leftRef, rightRef, 4000.0, 1000.0, 12000.0);

    CHECK(left.commandedVoltage() == leftRef.commandedVoltage());
    CHECK(right.commandedVoltage() == rightRef.commandedVoltage());
}

TEST_CASE("TankDrivetrain setVelocity drives wheels toward the target") {
    pros::MotorGroup left{1};
    pros::MotorGroup right{2};
    TankDrivetrain tank(left, right, 10.5, 4.0);
    tank.setVelocityGains(PID(0.05, 0.0, 0.0, 0.0, true), PID(0.05, 0.0, 0.0, 0.0, true), Feedforward());

    left.setActualVelocityRpm(0.0);
    right.setActualVelocityRpm(0.0);

    tank.setVelocity(ChassisVelocityCommand{24.0, 0.0, 0.0});
    CHECK(std::abs(left.commandedVoltage()) > 0);
    CHECK(std::abs(right.commandedVoltage()) > 0);
    CHECK(left.commandedVoltage() == doctest::Approx(right.commandedVoltage()).epsilon(0.05));
}