#pragma once

#include "autumn/hardware/imu.hpp"
#include "autumn/hardware/motor_group.hpp"
#include "autumn/localization/tracking_wheel.hpp"
#include "autumn/util/pose.hpp"
#include "autumn/localization/odom_delta.hpp"
#include "autumn/util/units.hpp"

#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rtos.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace autumn {

struct OdomConfig {
    Length trackWidth = 10.5_in;
    Length wheelDiameter = 4_in;
    TrackingWheel* verticalWheel = nullptr;
    TrackingWheel* verticalWheel2 = nullptr;
    TrackingWheel* horizontalWheel = nullptr;
    TrackingWheel* horizontalWheel2 = nullptr;
    pros::Imu* imu = nullptr;
    pros::MotorGroup* leftMotors = nullptr;
    pros::MotorGroup* rightMotors = nullptr;
    Time updatePeriod = 10_ms;
    /** When true and dual tracking wheels exist, pair-derived heading replaces IMU delta. */
    bool preferWheelPairHeading = false;
};

class Odometry {
public:
    explicit Odometry(const OdomConfig& config);

    Odometry(Length trackWidth, Length wheelDiameter, TrackingWheel* verticalWheel, TrackingWheel* horizontalWheel,
             pros::Imu* imu, pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors);

    template <typename Config>
    static OdomConfig configFrom(Config& config) {
        return OdomConfig{
            .trackWidth = config.drivetrain.trackWidth(),
            .wheelDiameter = config.drivetrain.wheelDiameter(),
            .verticalWheel = &config.verticalTracker,
            .horizontalWheel = &config.horizontalTracker,
            .imu = &config.imu,
            .leftMotors = &config.leftMotors,
            .rightMotors = &config.rightMotors,
        };
    }

    class Builder {
    public:
        Builder& trackWidth(Length width) {
            config_.trackWidth = width;
            return *this;
        }
        Builder& wheelDiameter(Length diameter) {
            config_.wheelDiameter = diameter;
            return *this;
        }
        Builder& verticalWheel(TrackingWheel* wheel) {
            config_.verticalWheel = wheel;
            return *this;
        }
        Builder& verticalWheel2(TrackingWheel* wheel) {
            config_.verticalWheel2 = wheel;
            return *this;
        }
        Builder& horizontalWheel(TrackingWheel* wheel) {
            config_.horizontalWheel = wheel;
            return *this;
        }
        Builder& horizontalWheel2(TrackingWheel* wheel) {
            config_.horizontalWheel2 = wheel;
            return *this;
        }
        Builder& imu(pros::Imu* imuDevice) {
            config_.imu = imuDevice;
            return *this;
        }
        Builder& leftMotors(pros::MotorGroup* motors) {
            config_.leftMotors = motors;
            return *this;
        }
        Builder& rightMotors(pros::MotorGroup* motors) {
            config_.rightMotors = motors;
            return *this;
        }
        Builder& updatePeriod(Time period) {
            config_.updatePeriod = period;
            return *this;
        }
        Builder& preferWheelPairHeading(bool enabled) {
            config_.preferWheelPairHeading = enabled;
            return *this;
        }

        template <typename Config>
        Builder& fromConfig(Config& config) {
            config_ = Odometry::configFrom(config);
            return *this;
        }

        Odometry build() const { return Odometry(config_); }

    private:
        OdomConfig config_{};
    };

    void start();
    void stop();
    void reset(const Pose& pose = Pose{});
    void calibrateImu();

    Pose getPose() const;
    void setPose(const Pose& pose);

    /** Returns the most recent local odometry increment (empty if never updated). */
    OdomDelta getLastOdomDelta() const;

    /** Replay every delta with sequence strictly greater than seq. */
    std::vector<OdomDelta> getOdomDeltasSince(std::uint32_t seq) const;

    /** Newest-first deltas whose summed dt reaches maxAgeSec (partial last delta still included). */
    std::vector<OdomDelta> getRecentOdomDeltas(float maxAgeSec) const;

    OdomSnapshot getOdomSnapshot() const;

    /**
     * Sets pose only if the published sequence still equals expectedSeq.
     * @return true if the write was applied.
     */
    bool setPoseIfSeq(const Pose& pose, std::uint32_t expectedSeq, bool (*abortIf)() = nullptr);

    // One odometry tick. updateLoop() calls this, and host tests call it directly.
    void update();

    // Monotonic counter incremented every successful update (NlGanma odom seq pattern).
    std::uint32_t updateCount() const { return seq_; }

    /** Host tests only: bump seq without recording a delta to synthesize seq gaps. */
    void testingAdvanceSequence(std::uint32_t skip);

private:
    void updateLoop();
    void integrate(Length strafe, Length forward, Angle deltaHeading);
    void alignSensorsToPose();
    TrackingWheel* selectPrimaryVerticalWheel() const;
    Length readForwardDelta(Angle deltaHeading);
    Length readStrafeDelta(Angle deltaHeading);
    Angle headingDeltaFromWheelPairs() const;

    OdomConfig config_;
    Pose pose_;
    mutable pros::Mutex mutex_;
    pros::Task* task_ = nullptr;
    bool running_ = false;

    // HAL wrappers around the raw PROS devices in config_, giving disconnect
    // resilience for free. Built in the constructor.
    std::unique_ptr<hardware::IMU> imu_;
    std::unique_ptr<hardware::MotorGroup> leftDrive_;
    std::unique_ptr<hardware::MotorGroup> rightDrive_;

    double prevLeft_ = 0.0;
    double prevRight_ = 0.0;
    bool hasPrevDrive_ = false;

    static constexpr double kMaxWheelDeltaInPerTick = 24.0;

    static constexpr std::size_t kDeltaHistory = 256;
    std::array<OdomDelta, kDeltaHistory> deltaHistory_{};
    std::size_t deltaHead_ = 0;
    std::size_t deltaCount_ = 0;
    std::uint32_t seq_ = 0;
    std::uint32_t lastUpdateMs_ = 0;
    OdomDelta lastDelta_{};

    void recordDelta(float localX, float localY, float deltaTheta, float dt);
};

} // namespace autumn
