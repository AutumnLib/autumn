# Autumn

PROS library + template for VEX V5 auton: odometry, LemLib-style motions, optional MCL+EKF localization, and path following.

## Robot test today (this checkout)

Use this when the depot does not yet list the build you need.

1. Install [PROS CLI](https://pros.cs.purdue.edu/v5/getting-started/index.html) and open this folder as a PROS project.
2. Apply the kernel and LVGL versions pinned in `project.pros` (same as CI release workflow).
3. Edit ports and tuning in `src/main.cpp` (pattern below).
4. Build and upload:

```bash
make libautumn
make
```

5. Put the robot in disabled, pick an auton on the brain menu (controller left/right also cycles in disabled), then run auton or driver.

### Install from the depot (after a release is listed)

Use checkout build above until the depot files list the version you need.

**Stable** ([stable.json](https://github.com/AutumnLib/autumn/blob/depot/stable.json)) — non-prerelease releases. `stable.json` stays empty until the first non-prerelease ships.

```bash
pros conduct add-depot Autumn https://raw.githubusercontent.com/AutumnLib/autumn/depot/stable.json
pros conduct apply autumn
```

**Beta** ([beta.json](https://github.com/AutumnLib/autumn/blob/depot/beta.json)) — prereleases.

```bash
pros conduct add-depot Autumn https://raw.githubusercontent.com/AutumnLib/autumn/depot/beta.json
pros conduct apply autumn
```

Depot nickname `Autumn` is arbitrary. The template name in `apply` must be lowercase `autumn`.

## `src/main.cpp` pattern

One file for hardware, chassis, auton menu, and driver. Optional split: `templates/config.hpp`, `templates/autonomous.hpp`, and `templates/driver.hpp` still ship with the template zip if you prefer that layout.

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
    // chassis.calibrate(false); // skip IMU when testing without a gyro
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

**Auton selector:** `showLvglMenu()` is the brain touch UI. Call `pollDisabled(controller)` from `disabled()` so left/right on the partner/master controller changes the selection. With an SD card inserted, the chosen auton name is written to `/usd/autumn_auton.txt` and restored on boot (names may include spaces).

**Paths:** export from [Path.jerry.io](https://path.jerry.io) into `static/`, `ASSET(name_txt);`, then `chassis.follow(name_txt, lookahead, timeoutMs, reversed)`. Default `follow()` is LemLib-style polyline pursuit; the speed column is a 0–127 command, not Catmull–Rom. Planned pursuit and RAMSETE use `followPath` after `setProfiledDrive` (see [docs/index.md](docs/index.md)).

`TrackingWheel` is move-only—keep wheel objects alive for the life of `Odometry` / `Chassis`.

## Layout

```
include/autumn/   Library headers
src/autumn/       Library source (→ firmware/libautumn.a)
src/main.cpp      Your robot wiring
static/           Path text files
templates/        Optional split config / auton / driver (not required)
docs/             More detail
```

## Docs

- [docs/index.md](docs/index.md) — motions, profiled drive, `followPath`
- [docs/localization.md](docs/localization.md) — MCL + EKF resolver
- [docs/motion-ownership.md](docs/motion-ownership.md) — call chains

## License

MIT — see [LICENSE](LICENSE).