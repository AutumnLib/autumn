#pragma once

#include "autumn/motion/motion_fields.hpp"
#include "autumn/util/units.hpp"

#include <memory>

namespace autumn {

/** Owns odometry + optional resolver tasks and motion wiring (no chassis dependency). */
class Motion {
public:
    explicit Motion(MotionFields fields, Odometry* externalOdometry = nullptr);

    void start();
    void stop();

    Pose getPose() const;

    Odometry& odometry();
    const Odometry& odometry() const;

    IDrivetrain& drivetrain();
    const IDrivetrain& drivetrain() const;

    IScalarController& lateral();
    IScalarController& angular();

    MotionSettings settings();

    void replaceSettings(MotionSettings settings);

    localization::Resolver* resolver();
    const localization::Resolver* resolver() const;

    /** Poll wall-based relocalize until success or @p timeout (pre-auton reset UX). */
    bool runPreAutonRelocalize(Time timeout);

private:
    MotionFields fields_;
    Odometry* externalOdom_ = nullptr;
    std::unique_ptr<Odometry> ownedOdom_;
    bool started_ = false;
};

} // namespace autumn