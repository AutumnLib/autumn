#include "autumn/localization/odometry.hpp"

#include "autumn/logging/error_codes.hpp"

#include "pros/error.h"

#include <cmath>
#include <vector>

namespace autumn {

Odometry::Odometry(Length trackWidth, Length wheelDiameter, TrackingWheel* verticalWheel,
                   TrackingWheel* horizontalWheel, pros::Imu* imu, pros::MotorGroup* leftMotors,
                   pros::MotorGroup* rightMotors)
    : Odometry(OdomConfig{
          .trackWidth = trackWidth,
          .wheelDiameter = wheelDiameter,
          .verticalWheel = verticalWheel,
          .horizontalWheel = horizontalWheel,
          .imu = imu,
          .leftMotors = leftMotors,
          .rightMotors = rightMotors,
      }) {}

Odometry::Odometry(const OdomConfig& config) : config_(config) {
    if (config_.imu != nullptr) {
        imu_ = std::make_unique<hardware::V5IMU>(config_.imu);
    }
    if (config_.leftMotors != nullptr) {
        leftDrive_ = std::make_unique<hardware::MotorGroup>(config_.leftMotors);
    }
    if (config_.rightMotors != nullptr) {
        rightDrive_ = std::make_unique<hardware::MotorGroup>(config_.rightMotors);
    }
}

void Odometry::start() {
    if (running_) {
        return;
    }
    running_ = true;
    task_ = new pros::Task([this] { updateLoop(); });
}

void Odometry::stop() {
    running_ = false;
    if (task_ != nullptr) {
        pros::delay(static_cast<std::uint32_t>(to_milliseconds(config_.updatePeriod)) + 5);
        delete task_;
        task_ = nullptr;
    }
}

void Odometry::reset(const Pose& pose) {
    mutex_.take();
    pose_ = pose;
    hasPrevDrive_ = false;
    seq_ = 0;
    deltaHead_ = 0;
    deltaCount_ = 0;
    lastUpdateMs_ = 0;
    lastDelta_ = {};
    alignSensorsToPose();
    mutex_.give();
}

void Odometry::recordDelta(float localX, float localY, float deltaTheta, float dt) {
    ++seq_;
    OdomDelta delta{};
    delta.localX = localX;
    delta.localY = localY;
    delta.deltaTheta = deltaTheta;
    delta.dt = dt;
    delta.seq = seq_;
    lastDelta_ = delta;
    deltaHistory_[deltaHead_] = delta;
    deltaHead_ = (deltaHead_ + 1) % kDeltaHistory;
    if (deltaCount_ < kDeltaHistory) {
        ++deltaCount_;
    }
}

OdomDelta Odometry::getLastOdomDelta() const {
    mutex_.take();
    const OdomDelta copy = lastDelta_;
    mutex_.give();
    return copy;
}

std::vector<OdomDelta> Odometry::getOdomDeltasSince(std::uint32_t seq) const {
    mutex_.take();
    std::vector<OdomDelta> out;
    out.reserve(deltaCount_);
    for (std::size_t i = 0; i < deltaCount_; ++i) {
        const std::size_t idx = (deltaHead_ + kDeltaHistory - deltaCount_ + i) % kDeltaHistory;
        const OdomDelta& d = deltaHistory_[idx];
        if (d.seq > seq) {
            out.push_back(d);
        }
    }
    mutex_.give();
    return out;
}

std::vector<OdomDelta> Odometry::getRecentOdomDeltas(float maxAgeSec) const {
    mutex_.take();
    std::vector<OdomDelta> out;
    float age = 0.0f;
    out.reserve(deltaCount_);
    for (std::size_t i = 0; i < deltaCount_ && age < maxAgeSec; ++i) {
        const std::size_t idx = (deltaHead_ + kDeltaHistory - 1 - i) % kDeltaHistory;
        out.push_back(deltaHistory_[idx]);
        age += deltaHistory_[idx].dt;
    }
    mutex_.give();
    return out;
}

OdomSnapshot Odometry::getOdomSnapshot() const {
    mutex_.take();
    OdomSnapshot snap{pose_, seq_};
    mutex_.give();
    return snap;
}

bool Odometry::setPoseIfSeq(const Pose& pose, std::uint32_t expectedSeq, bool (*abortIf)()) {
    mutex_.take();
    if (seq_ != expectedSeq) {
        mutex_.give();
        return false;
    }
    if (abortIf != nullptr && abortIf()) {
        mutex_.give();
        return false;
    }
    pose_ = pose;
    alignSensorsToPose();
    mutex_.give();
    return true;
}

void Odometry::calibrateImu() {
    if (imu_ == nullptr) {
        return;
    }
    // PROS returns 1 on success and PROS_ERR on failure.
    if (imu_->calibrate(true) == PROS_ERR) {
        reportError(ErrorCode::OdomImuCal, "IMU calibrate failed");
    }
}

Pose Odometry::getPose() const {
    mutex_.take();
    const Pose copy = pose_;
    mutex_.give();
    return copy;
}

void Odometry::setPose(const Pose& pose) {
    mutex_.take();
    pose_ = pose;
    alignSensorsToPose();
    mutex_.give();
}

void Odometry::alignSensorsToPose() {
    if (imu_ != nullptr) {
        imu_->setRotation(pose_.theta);
    }
    for (TrackingWheel* wheel :
         {config_.verticalWheel, config_.verticalWheel2, config_.horizontalWheel, config_.horizontalWheel2}) {
        if (wheel != nullptr) {
            wheel->resetDeltaBaseline();
        }
    }
    hasPrevDrive_ = false;
}

TrackingWheel* Odometry::selectPrimaryVerticalWheel() const {
    TrackingWheel* primary = config_.verticalWheel;
    TrackingWheel* secondary = config_.verticalWheel2;
    if (primary == nullptr) {
        return secondary;
    }
    if (secondary == nullptr) {
        return primary;
    }
    // LemLib 0.5.6: prefer the wheel closer to the rotation center for forward travel.
    return std::abs(to_inches(primary->offset())) <= std::abs(to_inches(secondary->offset())) ? primary : secondary;
}

Angle Odometry::headingDeltaFromWheelPairs() const {
    if (config_.horizontalWheel != nullptr && config_.horizontalWheel2 != nullptr) {
        const double o1 = to_inches(config_.horizontalWheel->offset());
        const double o2 = to_inches(config_.horizontalWheel2->offset());
        const double separation = o1 - o2;
        if (std::abs(separation) > 1e-6) {
            const double d1 = to_inches(config_.horizontalWheel->peekLinearDelta());
            const double d2 = to_inches(config_.horizontalWheel2->peekLinearDelta());
            return radians(-(d1 - d2) / separation);
        }
    }
    if (config_.verticalWheel != nullptr && config_.verticalWheel2 != nullptr) {
        const double o1 = to_inches(config_.verticalWheel->offset());
        const double o2 = to_inches(config_.verticalWheel2->offset());
        const double separation = o1 - o2;
        if (std::abs(separation) > 1e-6) {
            const double d1 = to_inches(config_.verticalWheel->peekLinearDelta());
            const double d2 = to_inches(config_.verticalWheel2->peekLinearDelta());
            return radians(-(d1 - d2) / separation);
        }
    }
    return 0_rad;
}

Length Odometry::readForwardDelta(Angle deltaHeading) {
    TrackingWheel* wheel = selectPrimaryVerticalWheel();
    if (wheel == nullptr) {
        return 0_in;
    }
    return wheel->readAndResetDelta(deltaHeading);
}

Length Odometry::readStrafeDelta(Angle deltaHeading) {
    TrackingWheel* w1 = config_.horizontalWheel;
    TrackingWheel* w2 = config_.horizontalWheel2;
    if (w1 != nullptr && w2 != nullptr) {
        const Length d1 = w1->readAndResetDelta(deltaHeading);
        const Length d2 = w2->readAndResetDelta(deltaHeading);
        return inches((to_inches(d1) + to_inches(d2)) / 2.0);
    }
    if (w1 != nullptr) {
        return w1->readAndResetDelta(deltaHeading);
    }
    if (w2 != nullptr) {
        return w2->readAndResetDelta(deltaHeading);
    }
    return 0_in;
}

void Odometry::integrate(Length strafe, Length forward, Angle deltaHeading) {
    const double strafeIn = to_inches(strafe);
    const double forwardIn = to_inches(forward);
    const double dTheta = to_radians(deltaHeading);

    double localX = 0.0;
    double localY = 0.0;
    if (std::abs(dTheta) < 1e-6) {
        localX = strafeIn;
        localY = forwardIn;
    } else {
        // Arc-to-chord conversion is applied here only (not on raw wheel/drive deltas).
        const double factor = 2.0 * std::sin(dTheta / 2.0) / dTheta;
        localX = factor * strafeIn;
        localY = factor * forwardIn;
    }

    const double heading = to_radians(pose_.theta) + dTheta / 2.0;
    const double cosH = std::cos(heading);
    const double sinH = std::sin(heading);

    // LemLib 0.5.6: heading 0 = +y, clockwise positive.
    pose_.x += inches(localY * sinH - localX * cosH);
    pose_.y += inches(localY * cosH + localX * sinH);
    pose_.theta = wrapAngle(pose_.theta + deltaHeading);
}

void Odometry::update() {
    mutex_.take();
    const Angle prevTheta = pose_.theta;
    mutex_.give();

    const bool hasImu = imu_ != nullptr;
    const bool hasHorizPair =
        config_.horizontalWheel != nullptr && config_.horizontalWheel2 != nullptr;
    const bool hasVertPair = config_.verticalWheel != nullptr && config_.verticalWheel2 != nullptr;
    Angle imuTheta = prevTheta;
    Angle deltaHeading{0_rad};
    Angle imuDeltaHeading{0_rad};
    if (hasImu) {
        imuTheta = imu_->getRotation();
        // The V5 inertial reports 0..360, so a robot crossing zero computes a
        // ~-350 deg step from 355 to 5. Wrap the difference into +-180 so the
        // chord factor stays near 1 and the pose keeps its translation.
        imuDeltaHeading = wrapAngle(imuTheta - prevTheta);
        deltaHeading = imuDeltaHeading;
    }

    Length deltaLeft{0_in};
    Length deltaRight{0_in};
    const bool haveDrive = leftDrive_ != nullptr && rightDrive_ != nullptr;
    if (haveDrive) {
        const double left = to_radians(leftDrive_->getAngle()) / (2.0 * M_PI);
        const double right = to_radians(rightDrive_->getAngle()) / (2.0 * M_PI);
        const double wheelCirc =
            M_PI * to_inches(config_.wheelDiameter > 0_in ? config_.wheelDiameter : inches(4.0));
        if (hasPrevDrive_) {
            deltaLeft = inches((left - prevLeft_) * wheelCirc);
            deltaRight = inches((right - prevRight_) * wheelCirc);
            if (std::abs(to_inches(deltaLeft)) > kMaxWheelDeltaInPerTick) {
                deltaLeft = 0_in;
            }
            if (std::abs(to_inches(deltaRight)) > kMaxWheelDeltaInPerTick) {
                deltaRight = 0_in;
            }
        }
        prevLeft_ = left;
        prevRight_ = right;
        hasPrevDrive_ = true;
    }

    if (config_.preferWheelPairHeading && (hasHorizPair || hasVertPair)) {
        deltaHeading = headingDeltaFromWheelPairs();
    } else if (!hasImu) {
        if (hasHorizPair || hasVertPair) {
            deltaHeading = headingDeltaFromWheelPairs();
        } else if (haveDrive && config_.verticalWheel == nullptr && config_.verticalWheel2 == nullptr) {
            const double track = to_inches(config_.trackWidth);
            if (track > 1e-6) {
                // Left side forward is clockwise.
                deltaHeading = radians((to_inches(deltaLeft) - to_inches(deltaRight)) / track);
            }
        }
    }

    Length forward{0_in};
    if (selectPrimaryVerticalWheel() != nullptr) {
        forward = readForwardDelta(deltaHeading);
    } else if (haveDrive && hasPrevDrive_) {
        // Algebraically matches RW mean of per-side arcToChord with ±track/2 when the
        // same dθ is used for chord on both sides (see test_odom_tank_chord_equivalence).
        // If deltaHeading comes from the IMU but differs from encoder-implied heading,
        // RW odomStep and this path can diverge; parity keeps IMU heading with encoder forward.
        forward = inches((to_inches(deltaLeft) + to_inches(deltaRight)) / 2.0);
    }

    Length strafe = readStrafeDelta(deltaHeading);

    if (hasImu && !config_.preferWheelPairHeading && !hasHorizPair && !hasVertPair &&
        std::abs(to_degrees(imuDeltaHeading)) > 170.0) {
        // Reject an impossible IMU step; fall back to drivetrain heading if available.
        deltaHeading = 0_rad;
        if (haveDrive && hasPrevDrive_) {
            const double track = to_inches(config_.trackWidth);
            if (track > 1e-6) {
                deltaHeading = radians((to_inches(deltaLeft) - to_inches(deltaRight)) / track);
            }
        }
    }

    const float localX = static_cast<float>(to_inches(strafe));
    const float localY = static_cast<float>(to_inches(forward));
    const float dTheta = static_cast<float>(to_radians(deltaHeading));
    const std::uint32_t nowMs = pros::millis();
    const float dt =
        lastUpdateMs_ == 0 ? 0.01f : static_cast<float>(nowMs - lastUpdateMs_) / 1000.0f;

    mutex_.take();
    lastUpdateMs_ = nowMs;
    integrate(strafe, forward, deltaHeading);
    recordDelta(localX, localY, dTheta, dt);
    mutex_.give();
}

void Odometry::updateLoop() {
    std::uint32_t prev = pros::millis();
    while (running_) {
        update();
        pros::Task::delay_until(&prev, static_cast<std::uint32_t>(to_milliseconds(config_.updatePeriod)));
    }
}

void Odometry::testingAdvanceSequence(std::uint32_t skip) {
    mutex_.take();
    seq_ += skip;
    mutex_.give();
}

} // namespace autumn
