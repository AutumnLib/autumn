#pragma once

#include "autumn/localization/ekf.hpp"
#include "autumn/localization/mcl.hpp"

#include <array>
#include <cstdint>

namespace autumn::localization {

struct FusionConfig {
    std::uint32_t ekfPeriodMs = 10;
    std::uint32_t mclPeriodMs = 50;
    float nisGate = 9.21f;
    int minCorrectionSensors = 3;
    float minConfidence = 0.4f;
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
};

struct LocalizationConfig {
    FieldConfig field{};
    MCLConfig mcl{};
    EKFConfig ekf{};
    FusionConfig fusion{};
    std::array<SensorConfig, 4> sensors{};
};

} // namespace autumn::localization