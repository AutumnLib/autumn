#include "main.h"

#include "autumn/autumn.hpp"
#include "templates/autonomous.hpp"
#include "templates/config.hpp"
#include "templates/driver.hpp"

#include <cstdio>
#include <memory>
#include <vector>

namespace {

TemplateConfig templateConfig;
autumn::Odometry odometry{
    templateConfig.drivetrain.trackWidth(),
    templateConfig.drivetrain.wheelDiameter(),
    &templateConfig.verticalTracker,
    &templateConfig.horizontalTracker,
    &templateConfig.imu,
    &templateConfig.leftMotors,
    &templateConfig.rightMotors};

autumn::Chassis chassis(
    autumn::Drivetrain{&templateConfig.leftMotors, &templateConfig.rightMotors, templateConfig.drivetrain.trackWidthIn,
                       templateConfig.drivetrain.wheelDiameterIn, 2.0},
    autumn::fromPid(templateConfig.pidDefaults.lateral),
    autumn::fromPid(templateConfig.pidDefaults.angular),
    autumn::OdomSensors{&templateConfig.verticalTracker, nullptr, &templateConfig.horizontalTracker, nullptr,
                       &templateConfig.imu},
    odometry, templateConfig.throttleCurve, templateConfig.steerCurve);

TemplateAuto templateAuto{chassis};
TemplateDriver templateDriver{templateConfig, chassis};

autumn::AutonSelector autonSelector;

std::vector<std::unique_ptr<pros::Task>> driverTasks;
std::unique_ptr<pros::Task> poseDisplayTask;

} // namespace

void initialize() {
    chassis.refreshMotionSettings();
    odometry.calibrateImu();
    chassis.start();

    for (const auto& route : templateAuto.getRoutes().routes) {
        autonSelector.addAutons(route.name, route.routine);
    }
    autonSelector.showLvglMenu();

    poseDisplayTask = std::make_unique<pros::Task>([] {
        char buffer[64];
        while (true) {
            const auto pose = chassis.getPose();
            std::snprintf(buffer, sizeof(buffer), "X: %.2f Y: %.2f Theta: %.1f", autumn::to_inches(pose.x),
                          autumn::to_inches(pose.y), autumn::to_degrees(pose.theta));
            autonSelector.setPoseText(buffer);
            pros::delay(50);
        }
    });
}

void disabled() { autonSelector.pollDisabled(templateConfig.controller); }

void competition_initialize() {}

void autonomous() { autonSelector.runSelected(autonSelector.selectedIndex()); }

void opcontrol() {
    templateDriver.onStart();

    for (const auto& task : templateDriver.tasks()) {
        driverTasks.push_back(std::make_unique<pros::Task>(task));
    }

    templateDriver.run();

    for (auto& task : driverTasks) {
        task->remove();
    }
    driverTasks.clear();

    templateDriver.onEnd();
}