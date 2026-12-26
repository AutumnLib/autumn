# Autumn documentation

VEX V5 PROS auton library. **Robot bring-up:** see the [README](../README.md) checkout build and `src/main.cpp` pattern.

## Build

From a git checkout (same as robot test):

```bash
make libautumn
make
```

## Wiring recap

- `TrackingWheel{rotationPort, wheelDiameterIn, offsetIn}` owns the `pros::Rotation` on that port.
- `Odometry{trackWidth, wheelDiameter, vertical, horizontal, imu, left, right}` field constructor wires tank odometry.
- `OdomSensors` lists tracking wheels and IMU pointers for `Chassis` (dual vertical/horizontal slots exist).
- `fromPid(pidDefaults.lateral)` and `fromPid(pidDefaults.angular)` feed the two `ControllerSettings` arguments on `Chassis`.
- `chassis.calibrate()` runs IMU calibration; `chassis.calibrate(false)` skips it.
- Auton: `addAutons`, `showLvglMenu`, `pollDisabled` in `disabled()`, `runSelected` in `autonomous()`. SD file: `/usd/autumn_auton.txt`.

Optional: `templates/config.hpp` + `templates/autonomous.hpp` + `templates/driver.hpp` split the same ideas (shipped in the template zip).

## Team motions

Inches, degrees, and milliseconds at the `Chassis` API.

```cpp
chassis.setPose(0, 0, 0);
chassis.moveToPoint(24, 0, 4000);
chassis.moveToPose(autumn::Pose(24, 24, 90), 4000);
chassis.turnToHeading(90, 2000);
chassis.follow(path_txt, 15, 6000, false);  // polyline pursuit; column 3 = 0–127 command
```

`moveToPose` is LemLib boomerang (voltage PID). It does not switch to profiled drive when `setProfiledDrive` is set. Use `moveToPoseProfiled` for velocity-loop pose moves.

`setProfiledDrive(Feedforward(kV, kA, kS), leftVelPid, rightVelPid)` wires wheel-speed loops. Feedforward order is kV, kA, kS (RW-Template uses kS, kV, kA).

**Planned paths:** `followPath` needs `setProfiledDrive`. Choose geometry (`PathGeometry::Polyline` or `CatmullRom`) and tracker (`PathTracker::Pursuit` or `Ramsete`) independently. Column 3 is a 0–127 speed cap, not a motor command. Jerry.io exports use the same text format as LemLib; default `follow()` still follows straight chords between knots (polyline pursuit), not a jerry.io Catmull–Rom import.

```cpp
chassis.setProfiledDrive(ff, leftVel, rightVel);
autumn::PathFollowParams params;
params.geometry = autumn::PathGeometry::CatmullRom;
params.tracker = autumn::PathTracker::Ramsete;
chassis.followPath(path_txt, 6000, false, params);
```

## Paths

```
x,y,speed
0,0,24
24,0,24
endData
```

`ASSET(my_path_txt);` then pass to `follow` or `followPath`.

## Localization

Optional distance-sensor MCL + EKF: [localization.md](localization.md).

## Architecture

Call chains and threads: [motion-ownership.md](motion-ownership.md). Velocity vs voltage notes: [velocity-voltage-and-open-problems.md](velocity-voltage-and-open-problems.md).

## Maintainers

Release: dispatch GitHub Actions **Create Release** (`.github/workflows/release.yml`) with a version string and prerelease flag. That builds the zip, publishes a GitHub Release, and runs **Update Depot** for `beta.json` / `stable.json` on the `depot` branch.

Teams install from the depot only after a release is listed there; until then, build the library from a checkout as in the README.