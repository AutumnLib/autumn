#pragma once

#include "autumn/localization/localization_config.hpp"
#include "autumn/localization/math.hpp"
#include "autumn/util/pose.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#if defined(AUTUMN_FUSION_TRACE)
#include <string>
#endif

namespace autumn {

class Odometry;

namespace localization {

struct FusionDebug {
    LocPose fusedPose{};
    LocPose mclPose{};
    LocPose ekfPose{};
    float mclConfidence = 0.0f;
    float lastNis = -1.0f;
    int activeSensors = 0;
    bool mclValid = false;
    bool correctionAccepted = false;
    std::uint32_t correctionRejectMask = 0;
};

enum CorrectionRejectMask : std::uint32_t {
    kRejectTurnSuppressed = 1u << 0,
    kRejectSensorsStale = 1u << 1,
    kRejectNotEnoughSensors = 1u << 2,
    kRejectUnstableCandidate = 1u << 3,
    kRejectPoseDelta = 1u << 4,
    kRejectReadiness = 1u << 5,
    kRejectNis = 1u << 6,
    kRejectNoMeasurement = 1u << 7,
    kRejectMotionSuppressed = 1u << 9,
};

/** MCL + EKF fusion task that corrects Odometry pose with gated range updates. */
class Fusion {
public:
    void configure(const LocalizationConfig& config, Odometry& odom);

    void start();
    void stop();
    bool isRunning() const;

    void syncPose(Pose pose);
    void setMotionCorrectionSuppressed(bool suppressed);
    bool isMotionCorrectionSuppressed() const;

    void requestBoundaryReanchor();
    void clearBoundaryReanchor();
    bool applyStagedBoundaryReanchor();

    Pose getFusedPose() const;
    FusionDebug getDebug() const;

    void resetFilters(Pose pose);

    Odometry* odom_ = nullptr;
    LocalizationConfig config_{};
    bool configured_ = false;
};

#if defined(AUTUMN_FUSION_TRACE)
/** Returns buffered fusion rows as an NlGanma-style CSV block and clears the buffer. */
std::string flushFusionTraceCsv();
void clearFusionTraceBuffer();
std::size_t fusionTraceRowCount();
#endif

} // namespace localization
} // namespace autumn