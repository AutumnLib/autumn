# Getting started

Autumn uses inches, degrees, and milliseconds on `Chassis`. Wire hardware in `src/main.cpp` as in the [README](../README.md).

## Autonomous moves

```cpp
chassis.setPose(0, 0, 0);
chassis.moveToPoint(24, 0, 4000);
chassis.moveToPose(autumn::Pose(24, 24, 90), 4000);
chassis.turnToHeading(90, 2000);
chassis.follow(path_txt, 15, 6000, false);
```

`moveToPose` uses LemLib-style boomerang control on the voltage loop. For velocity-loop pose moves after you call `setProfiledDrive`, use `moveToPoseProfiled`.

`setProfiledDrive(Feedforward(kV, kA, kS), leftVelPid, rightVelPid)` sets wheel-speed PID and feedforward for profiled routines.

## Paths

Export a path from [Path.jerry.io](https://path.jerry.io) into `static/`, declare it with `ASSET(my_path_txt);`, then pass it to `follow` or `followPath`.

File format:

```
x,y,speed
0,0,24
24,0,24
endData
```

The third column is a 0–127 speed value for `follow`, not a motor voltage.

Default `follow()` connects straight segments between points (polyline pursuit). For splines or RAMSETE tracking, call `setProfiledDrive` first, then `followPath` with `PathFollowParams` (`PathGeometry`, `PathTracker`).

## Driver

In `opcontrol()`, use `chassis.tank`, `chassis.arcade`, or `chassis.curvature` with controller axes.

## Localization

Optional MCL + EKF over distance sensors: [localization.md](localization.md).