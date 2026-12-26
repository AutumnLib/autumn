# Autumn

PROS template and library for VEX V5 autonomous driving: wheel odometry, point and pose moves, path following, and optional distance-sensor localization.

## Install

Install [PROS CLI](https://pros.cs.purdue.edu/v5/getting-started/index.html), then add the Autumn depot and apply the template. The nickname `Autumn` can be anything; the template name in `apply` must be lowercase `autumn`.

**Stable** (non-prerelease releases). `stable.json` stays empty until the first non-prerelease ships.

```bash
pros conduct add-depot Autumn https://raw.githubusercontent.com/AutumnLib/autumn/depot/stable.json
pros conduct apply autumn
```

**Beta** (prereleases).

```bash
pros conduct add-depot Autumn https://raw.githubusercontent.com/AutumnLib/autumn/depot/beta.json
pros conduct apply autumn
```

Open the project folder in your editor, set motor ports and dimensions in `src/main.cpp`, and run `make` to build and upload.

## Build from a git checkout

Use this when you need a library build that is not on the depot yet, or when you are changing Autumn itself.

1. Clone [AutumnLib/autumn](https://github.com/AutumnLib/autumn) and open it as a PROS project.
2. Match the kernel and LVGL versions in `project.pros`.
3. Build:

```bash
make libautumn
make
```

## `src/main.cpp`

One file holds hardware, chassis, auton menu, and driver code. You can instead use `templates/config.hpp`, `templates/autonomous.hpp`, and `templates/driver.hpp` if you want that split.

```cpp
#include "main.h"
#include "autumn/autumn.hpp"

namespace {

pros::Controller controller{pros::E_CONTROLLER_MASTER};
pros::MotorGroup leftMotors{-5, 4, -3};
pros::MotorGroup rightMotors{6, -9, 7};
pros::Imu imu{10};

// Rotation port, wheel diameter (in), lateral offset from robot center (in)
autumn::TrackingWheel verticalTracker{-11, 2.75, -2.5};
autumn::TrackingWheel horizontalTracker{20, 2.75, -5.75};

autumn::DrivetrainSpec drivetrainSpec{};
autumn::PIDDefaults pidDefaults{};

autumn::Odometry odometry{drivetrainSpec.trackWidth(), drivetrainSpec.wheelDiameter(),
                          &verticalTracker, &horizontalTracker, &imu, &leftMotors, &rightMotors};

autumn::Chassis chassis(
    autumn::Drivetrain{&leftMotors, &rightMotors, drivetrainSpec.trackWidthIn, drivetrainSpec.wheelDiameterIn,
                       drivetrainSpec.gearRatio},
    autumn::fromPid(pidDefaults.lateral), autumn::fromPid(pidDefaults.angular),
    autumn::OdomSensors{&verticalTracker, nullptr, &horizontalTracker, nullptr, &imu}, odometry);

autumn::AutonSelector autonSelector;

} // namespace

void initialize() {
    chassis.refreshMotionSettings();
    chassis.calibrate();        // IMU calibration (default)
    // chassis.calibrate(false); // skip IMU if you have no gyro
    chassis.start();

    autonSelector.addAutons("Default", [] {
        chassis.setPose(0, 0, 0);
        chassis.moveToPoint(24, 0, 4000);
        chassis.waitUntilDone();
    });
    autonSelector.addAutons("Skills", [] { /* your routine */ });

    autonSelector.showLvglMenu();
}

void disabled() { autonSelector.pollDisabled(controller); }

void autonomous() { autonSelector.runSelected(autonSelector.selectedIndex()); }

void opcontrol() {
    while (true) {
        chassis.arcade(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                       controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        pros::delay(10);
    }
}
```

`showLvglMenu()` shows the auton picker on the brain. Call `pollDisabled(controller)` from `disabled()` so the controller left/right buttons change the selection. With an SD card, the selected name is saved in `/usd/autumn_auton.txt` and restored on boot.

`TrackingWheel` is move-only: keep each wheel object alive for as long as `Odometry` and `Chassis` use it.

More on moves and paths: [docs/getting-started.md](docs/getting-started.md). Distance-sensor localization: [docs/localization.md](docs/localization.md).

## License

MIT — see [LICENSE](LICENSE).