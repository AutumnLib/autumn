#pragma once

#include "autumn/hardware/encoder.hpp"
#include "autumn/util/units.hpp"

#include "pros/rotation.hpp"

#include <memory>

namespace autumn {

class TrackingWheel {
public:
    TrackingWheel() = default;

    // Interface-based: consumes any hardware::Encoder (non-owning).
    TrackingWheel(hardware::Encoder* encoder, Length wheelDiameter, Length offsetFromCenter);

    // Adapter ctors: wrap a raw pros::Rotation in an owned V5RotationEncoder so
    // existing configs keep compiling.
    TrackingWheel(pros::Rotation* encoder, Length wheelDiameter, Length offsetFromCenter);
    TrackingWheel(pros::Rotation* encoder, double wheelDiameterIn, double offsetFromCenterIn)
        : TrackingWheel(encoder, inches(wheelDiameterIn), inches(offsetFromCenterIn)) {}

    /** Owns a pros::Rotation constructed on rotationPort. */
    TrackingWheel(int rotationPort, double wheelDiameterIn, double offsetFromCenterIn);

    TrackingWheel(const TrackingWheel&) = delete;
    TrackingWheel& operator=(const TrackingWheel&) = delete;
    TrackingWheel(TrackingWheel&&) noexcept = default;
    TrackingWheel& operator=(TrackingWheel&&) noexcept = default;

    void setEncoder(hardware::Encoder* encoder);
    void setEncoder(pros::Rotation* encoder);
    void setWheelDiameter(Length diameter);
    void setOffset(Length offset);

    Length readDistance() const;
  /**
     * Encoder delta since the last read, without center-offset compensation.
     * Does not advance the stored baseline (see readAndResetDelta).
     */
    Length peekLinearDelta() const;
    Length readAndResetDelta();
    Length readAndResetDelta(Angle deltaHeading);

    /** Re-anchor delta tracking to the encoder's current reading. */
    void resetDeltaBaseline();

    Length offset() const { return offset_; }

private:
    std::unique_ptr<pros::Rotation> ownedRotation_;
    std::shared_ptr<hardware::Encoder> encoder_;
    Length wheelDiameter_{2.75_in};
    Length offset_{0_in};
    double previousPosition_ = 0.0;
    bool hasPrevious_ = false;
};

} // namespace autumn
