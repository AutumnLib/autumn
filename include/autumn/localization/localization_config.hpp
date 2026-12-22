#pragma once

#include "autumn/localization/ekf.hpp"
#include "autumn/localization/mcl.hpp"

#include <array>
#include <cstdint>

namespace autumn::localization {

struct ResolverConfig {
    std::uint32_t ekfPeriodMs = 10;
    std::uint32_t mclPeriodMs = 50;
    float nisGate = 9.21f;
    /** Scales MCL planar measurement covariance before EKF update (odom correlation). */
    float mclMeasurementCovarianceScale = 4.0f;
    int minCorrectionSensors = 3;
    float minConfidence = 0.4f;
    bool enableMclAliasRecovery = true;
    float mclRecoveryMinConfidence = 0.45f;
    float mclRecoveryNisMultiplier = 2.0f;
    float mclRecoveryMaxPoseDeltaXY = 5.0f;
    float mclRecoveryMaxHeadingDelta = 0.20944f; // 12 deg
    float mclRecoveryMinCombinedVarXY = 32.0f;
    float aliasRecoveryLowEssRatio = 0.15f;
    float aliasRecoveryMinOdomInnovationXY = 8.0f;
    int aliasRecoveryStableScans = 3;
    float maxVarXY = 36.0f;
    float maxVarTheta = 0.12f;
    float maxMeasurementDeltaXY = 3.0f;
    float maxCorrectionXY = 0.5f;
    float maxCorrectionTheta = 0.1f;
    float blend = 1.0f;
    bool enableBoundaryReanchor = true;
    float maxBoundaryCorrectionXY = 2.5f;
    float maxBoundaryCorrectionTheta = 0.0872665f;
    float initStdXY = 3.0f;
    float initStdTheta = 0.2f;
    std::uint32_t sensorStaleMs = 500;
    /** Compensate distance sensor latency by raycasting from a rewound odom pose (0 = off). */
    std::uint32_t distanceSampleDelayMs = 0;
    bool enableLocalGridRefine = false;
    float localGridStepXY = 0.25f;
    int localGridRadius = 1;
    /** Odom seq gaps >= this reset filters; smaller gaps only inflate covariance. 1 preserves legacy hard-reset behavior. */
    std::uint32_t odomSeqGapResetThreshold = 1;
};

struct LocalizationConfig {
    FieldConfig field{};
    MCLConfig mcl{};
    EKFConfig ekf{};
    ResolverConfig resolver{};
    std::array<SensorConfig, 4> sensors{};
};

} // namespace autumn::localization