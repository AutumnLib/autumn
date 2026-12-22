#pragma once

#include <array>
#include <random>
#include <vector>

#include "autumn/localization/odom_delta.hpp"
#include "autumn/localization/math.hpp"
#include "pros/distance.hpp"

namespace autumn::localization {
struct FieldConfig {
        float minX = -72.0f;
        float maxX = 72.0f;
        float minY = -72.0f;
        float maxY = 72.0f;
        float fieldMargin = 0.0f; // inches, shrink valid region by this (robot radius + tolerance)
        float obstacleMargin = 0.0f; // inches, inflate obstacle collision boundaries

        struct Obstacle {
                enum class Type { Circle, Rect };
                Type type = Type::Rect;
                float x = 0.0f;
                float y = 0.0f;
                float radius = 0.0f; // for circles
                float halfW = 0.0f; // for rectangles
                float halfH = 0.0f; // for rectangles
        };

        std::vector<Obstacle> obstacles {};
};

struct SensorConfig {
        pros::Distance* sensor = nullptr;
        float dx = 0.0f; // inches, +right
        float dy = 0.0f; // inches, +forward
        float dtheta = 0.0f; // radians, +clockwise
        float minRange = 1.0f; // inches
        float maxRange = 80.0f; // inches
        int minConfidence = 30; // 0-63, PROS confidence
        int minObjectSize = 50; // PROS object_size; reject below when size is reported
        int maxObjectSize = 401;
        /** Full beam width in degrees; 0 uses center ray only. */
        float fovDeg = 0.0f;
};

struct SensorMeasurementDebug {
        float distance = -1.0f;
        float objectVelocity = 0.0f;
        int confidence = -1;
        int objectSize = -1;
        bool inRange = false;
        bool confidenceAccepted = false;
        bool used = false;
};

struct SensorObservation {
        float distance = -1.0f; // inches
        float objectVelocity = 0.0f; // m/s
        int confidence = -1; // -1 means unavailable
        int objectSize = -1;
        bool available = false;
};

struct MCLConfig { // TUNE
        int numParticles = 500;
        float sensorStd = 2.0f; // inches
        float outlierThreshold = 6.0f; // inches
        // Weight multiplier for readings beyond outlierThreshold. Applied as
        // min(outlierWeight, blended likelihood at the threshold) so an outlier
        // can never outweigh an inlier regardless of how this is tuned.
        float outlierWeight = 0.2f;
        float minWeight = 1e-9f;
        float resampleEssRatio = 0.5f;
        float motionStdXY = 0.35f; // inches
        float motionStdXYPerIn = 0.03f;
        float motionStdTheta = 0.01f; // radians
        float motionStdThetaPerRad = 0.02f;
        float motionLateralStdPerRad = 0.0f; // inches of extra side spread per radian turned
        float motionLateralStdPerInRad = 0.0f; // inches of extra side spread per inch-forward*radian-turn
        float motionLateralBiasPerRad = 0.0f; // inches of signed side drift per radian turned
        float motionLateralBiasPerInRad = 0.0f; // inches of signed side drift per inch-forward*radian-turn
        int minActiveSensors =
            2; // If too high, MCL often refuses to produce valid updates. If too low, weak updates slip through.
        float maxStepXY = 1.0f; // deprecated: resolver-stage correction limits are used instead, no need to tune
        float maxStepTheta = 0.35f; // deprecated: resolver-stage correction limits are used instead, no need to tune
        float initStdXY = 6.0f; // inches initialize particles in a circle around the robot
        float initStdTheta = 0.053f; // radians (~3 deg) initialize particles in a circle around the robot
        float confidenceMaxSpread = 24.0f; // inches (2 ft)
        float rougheningStdXY = 0.15f; // inches, post-resample jitter
        float rougheningStdTheta = 0.005f; // radians, post-resample jitter
        // Inches of extra side spread per radian turned since the last resample or reset (not per scan);
        // injected only when a scan resamples, with the accumulated turn capped at pi.
        float sideRougheningStdPerRad = 0.0f;
        float aliasRecoveryInitStdXY = 24.0f; // inches; large enough to spread particles field-wide on 144" fields
        /** Ignore a new reading when it changes less than this vs the last used sample (inches, 0=off). */
        float readingDebounceIn = 0.0f;
        /** RW finishCorrection EMA alphas and fresh-particle reinjection after resample. */
        float finishCorrectionSlowAlpha = 0.05f;
        float finishCorrectionFastAlpha = 0.35f;
        float finishCorrectionFreshFraction = 0.12f;
        float finishCorrectionLikelihoodRatio = 0.42f;
};

struct MCLMeasurement {
        autumn::localization::LocPose pose {0, 0, 0};
        Mat3 covariance = Mat3::identity(1.0f);
        float confidence = 0.0f; // 0..1
        float ess = 0.0f;
        int activeSensors = 0;
        bool valid = false;
        std::array<SensorMeasurementDebug, 4> sensorReadings {};
};

class MCL {
    public:
        void configure(const FieldConfig& field, const MCLConfig& cfg, const std::array<SensorConfig, 4>& sensors);
        // clampLocalSeed=false keeps the pre-2026-10 placement of a local seed's failed draws (field-uniform
        // scatter, same RNG consumption); start relocalization uses it so its gated commits stay unchanged.
        void reset(const autumn::localization::LocPose& pose, bool clampLocalSeed = true);
        void aliasRecoveryReseed(const autumn::localization::LocPose& anchor, bool globalSpread = false);
        void predict(const autumn::OdomDelta& delta);
        MCLMeasurement update();
        MCLMeasurement update(const std::array<SensorObservation, 4>& observations);

        /** Field-frame offset applied to particle poses during likelihood (sample-time correction). */
        void setMeasurementPoseShift(float shiftX, float shiftY);

    private:
        struct Particle {
                float x = 0.0f;
                float y = 0.0f;
                float theta = 0.0f;
                float weight = 1.0f;
        };

        FieldConfig field_ {};
        MCLConfig cfg_ {};
        std::array<SensorConfig, 4> sensors_ {};
        std::vector<Particle> particles_;
        // Avoid std::random_device during static initialization on embedded targets.
        std::mt19937 rng_ {1658u};
        bool configured_ = false;
        float accumulatedTurnMag_ = 0.0f;
        float measurementShiftX_ = 0.0f;
        float measurementShiftY_ = 0.0f;
        std::array<float, 4> lastUsedDistance_ {};
        std::array<bool, 4> haveLastUsedDistance_ {};
        float finishLikelihoodSlow_ = 0.0f;
        float finishLikelihoodFast_ = 0.0f;

        void injectFinishCorrectionFreshParticles();
        float raycastToField(float sx, float sy, float dirX, float dirY) const;
        float expectedDistance(const Particle& p, const SensorConfig& sensor) const;
        bool isInsideObstacle(float x, float y) const;
};
} // namespace autumn::localization
