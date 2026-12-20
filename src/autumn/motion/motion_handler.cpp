#include "autumn/motion/motion_common.hpp"
#include "autumn/motion/motion_handler.hpp"

#include "autumn/localization/fusion.hpp"

#include "pros/rtos.hpp"

#include <optional>

namespace autumn::motion_handler {

static std::optional<pros::Task> motionTask = std::nullopt;
static localization::Fusion* gFusion = nullptr;

void setFusion(localization::Fusion* fusion) { gFusion = fusion; }

namespace {

void onMotionBegin() {
    if (gFusion == nullptr) {
        return;
    }
    gFusion->setMotionCorrectionSuppressed(true);
}

void onMotionEnd() {
    if (gFusion == nullptr) {
        return;
    }
    gFusion->setMotionCorrectionSuppressed(false);
    if (gFusion->config_.fusion.enableBoundaryReanchor) {
        gFusion->requestBoundaryReanchor();
        gFusion->applyStagedBoundaryReanchor();
    }
}

} // namespace

void move(std::function<void()> motion) {
    while (isMoving()) {
        pros::delay(5);
    }
    setMotionCancelled(false);
    resetMotionProgress();
    onMotionBegin();
    motionTask = pros::Task([motion] {
        if (pros::Task::notify_take(true, 0) == 0) {
            motion();
        }
        resetMotionProgress();
        onMotionEnd();
    });
}

bool isMoving() {
    if (!motionTask.has_value()) {
        return false;
    }
    const std::uint32_t state = motionTask->get_state();
    return state != pros::E_TASK_STATE_DELETED && state != pros::E_TASK_STATE_INVALID;
}

void cancel() {
    setMotionCancelled(true);
    if (isMoving()) {
        motionTask->notify();
    }
}

void waitUntilPoint(Pose target, Length radius, std::function<Pose()> poseGetter) {
    while (isMoving()) {
        if (poseGetter().distance(target) <= radius) {
            return;
        }
        pros::delay(5);
    }
}

void waitUntilDistance(Length distance, std::function<Pose()> poseGetter) {
    Pose previous = poseGetter();
    double traveled = 0.0;
    while (isMoving()) {
        const Pose current = poseGetter();
        traveled += to_inches(current.distance(previous));
        previous = current;
        if (inches(traveled) >= distance) {
            return;
        }
        pros::delay(5);
    }
}

void waitUntilTraveled(Length distance) {
    while (isMoving() && motionPathDistance() < to_inches(distance)) {
        pros::delay(5);
    }
}

void waitUntilTurned(Angle amount) {
    while (isMoving() && motionTurnDegrees() < to_degrees(amount)) {
        pros::delay(5);
    }
}

} // namespace autumn::motion_handler
