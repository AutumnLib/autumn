// Resolver orchestration adapted from NlGanma/vex-v5-localization (MIT).

#include "autumn/localization/resolver.hpp"

#include "autumn/localization/ekf.hpp"
#include "autumn/localization/mcl.hpp"
#include "autumn/localization/odometry.hpp"
#include "autumn/localization/relocalize.hpp"

#include "pros/rtos.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#if defined(AUTUMN_RESOLVER_TRACE)
#include <sstream>
#include <string>
#include <vector>
#endif

namespace autumn::localization {
namespace {

constexpr float kMinDtScale = 0.5f;
constexpr float kMaxDtScale = 2.0f;
constexpr float kMclCorrectionMaxTurnRate = 4.36332312999f;
constexpr int kMclThreeSensorStableScans = 2;
constexpr int kMclTwoSensorStableScans = 4;
constexpr float kMclCandidateAgreementXY = 1.25f;
constexpr float kPlanarRangeHeadingVariance = 1.0f;

LocPose predictPoseOnly(LocPose pose, const OdomDelta& delta) {
    const float dx = delta.localX;
    const float dy = delta.localY;
    const float dtheta = delta.deltaTheta;
    const float avgHeading = pose.theta + dtheta * 0.5f;

    pose.x += dy * std::sin(avgHeading) + dx * -std::cos(avgHeading);
    pose.y += dy * std::cos(avgHeading) + dx * std::sin(avgHeading);
    pose.theta = wrapRad(pose.theta + dtheta);
    return pose;
}

Mat3 makeInitialCovariance(const ResolverConfig& fusion) {
    Mat3 p0 = Mat3::identity(1.0f);
    p0.m[0][0] = fusion.initStdXY * fusion.initStdXY;
    p0.m[1][1] = fusion.initStdXY * fusion.initStdXY;
    p0.m[2][2] = fusion.initStdTheta * fusion.initStdTheta;
    return p0;
}

void stripHeadingFromMeasurement(LocPose& pose, Mat3& covariance, float trustedHeading) {
    pose.theta = trustedHeading;
    covariance.m[0][2] = 0.0f;
    covariance.m[1][2] = 0.0f;
    covariance.m[2][0] = 0.0f;
    covariance.m[2][1] = 0.0f;
    covariance.m[2][2] = std::max(covariance.m[2][2], kPlanarRangeHeadingVariance);
}

void scaleMclPlanarMeasurementCovariance(Mat3& covariance, float scale) {
    if (scale <= 1.0f) {
        return;
    }
    covariance.m[0][0] *= scale;
    covariance.m[0][1] *= scale;
    covariance.m[1][0] *= scale;
    covariance.m[1][1] *= scale;
}

LocPose refineWithLocalGrid(const LocPose& seed, const LocPose& ekfPose, const Mat3& covariance, EKF& ekf,
                            const ResolverConfig& fusion) {
    if (!fusion.enableLocalGridRefine) {
        return seed;
    }
    LocPose best = seed;
    float bestNis = ekf.innovationNIS(seed, covariance);
    const int radius = std::max(0, fusion.localGridRadius);
    const float step = std::max(0.05f, fusion.localGridStepXY);
    for (int ix = -radius; ix <= radius; ++ix) {
        for (int iy = -radius; iy <= radius; ++iy) {
            LocPose candidate{seed.x + static_cast<float>(ix) * step, seed.y + static_cast<float>(iy) * step,
                              seed.theta};
            if (candidate.distance(ekfPose) > fusion.maxMeasurementDeltaXY) {
                continue;
            }
            const float nis = ekf.innovationNIS(candidate, covariance);
            if (nis < bestNis) {
                bestNis = nis;
                best = candidate;
            }
        }
    }
    return best;
}

LocPose limitStep(const LocPose& current, const LocPose& target, float maxXY, float maxTheta, float blend) {
    float dx = target.x - current.x;
    float dy = target.y - current.y;
    float dtheta = wrapRad(target.theta - current.theta);

    const float dist = std::hypot(dx, dy);
    if (maxXY > 0.0f && dist > maxXY) {
        const float scale = maxXY / dist;
        dx *= scale;
        dy *= scale;
    }
    if (maxTheta > 0.0f && std::fabs(dtheta) > maxTheta) {
        dtheta = std::copysign(maxTheta, dtheta);
    }

    LocPose limited{current.x + dx, current.y + dy, current.theta + dtheta};
    if (blend < 1.0f) {
        limited.x = current.x + blend * (limited.x - current.x);
        limited.y = current.y + blend * (limited.y - current.y);
        limited.theta = current.theta + blend * wrapRad(limited.theta - current.theta);
    }
    return limited;
}

struct StagedCorrection {
    LocPose delta{};
    std::uint32_t acceptedAtMs = 0;
    bool valid = false;
};

struct ResolverState {
    EKF ekf;
    MCL mcl;
    LocalizationConfig config{};
    Odometry* odom = nullptr;

    LocPose resolvedPose{};
    LocPose odomOnlyPose{};
    std::uint32_t lastSeq = 0;

    ResolverDebug debug{};
    pros::Mutex debugMutex;

    StagedCorrection staged{};
    pros::Mutex stagedMutex;

    bool pendingReset = false;
    LocPose pendingResetPose{};
    std::uint32_t pendingResetSeq = 0;
    pros::Mutex resetMutex;

    MCLMeasurement lastMeasurement{};
    float maxAngularRateSinceMcl = 0.0f;
    LocPose lastCandidatePose{};
    LocPose lastCandidateOdomOnlyPose{};
    int candidateStableScans = 0;
    bool haveCandidatePose = false;

    std::uint32_t lastActiveSensorMs = 0;
    std::vector<IPoseSource*> extraSources{};
};

ResolverState& state() {
    static ResolverState s;
    return s;
}

std::atomic<bool> gResolverRunning{false};
std::atomic<bool> gMotionSuppressed{false};
std::atomic<bool> gBoundaryPending{false};

pros::Task* task = nullptr;

#if defined(AUTUMN_RESOLVER_TRACE)
namespace {

struct ResolverTraceRow {
    std::uint32_t timeMs = 0;
    float odomX = 0.0f;
    float odomY = 0.0f;
    float ekfX = 0.0f;
    float ekfY = 0.0f;
    float mclConf = 0.0f;
    float nis = 0.0f;
    int activeSensors = 0;
    std::uint32_t rejectMask = 0;
    bool correctionAccepted = false;
};

constexpr std::size_t kResolverTraceCapacity = 128;
ResolverTraceRow gResolverTraceRing[kResolverTraceCapacity];
std::size_t gResolverTraceHead = 0;
std::size_t gResolverTraceCount = 0;

void recordResolverTraceRow(const ResolverTraceRow& row) {
    gResolverTraceRing[gResolverTraceHead] = row;
    gResolverTraceHead = (gResolverTraceHead + 1) % kResolverTraceCapacity;
    if (gResolverTraceCount < kResolverTraceCapacity) {
        ++gResolverTraceCount;
    }
}

} // namespace
#endif

void resetFiltersInternal(const LocPose& pose) {
    auto& s = state();
    s.ekf.setConfig(s.config.ekf);
    s.mcl.configure(s.config.field, s.config.mcl, s.config.sensors);
    const Mat3 p0 = makeInitialCovariance(s.config.resolver);
    s.ekf.reset(pose, p0);
    s.mcl.reset(pose);
    s.resolvedPose = pose;
    s.odomOnlyPose = pose;
    s.lastMeasurement = {};
    s.maxAngularRateSinceMcl = 0.0f;
    s.candidateStableScans = 0;
    s.haveCandidatePose = false;
    {
        s.stagedMutex.take();
        s.staged = {};
        s.stagedMutex.give();
    }
}

bool applyCorrectionToOdom(const LocPose& limited, std::uint32_t expectedSeq, bool motionSuppressed) {
    auto& s = state();
    if (s.odom == nullptr) {
        return false;
    }
    const Pose current = s.odom->getPose();
    const LocPose currentLoc = fromAutumnPose(current);
    const LocPose delta{limited.x - currentLoc.x, limited.y - currentLoc.y,
                        wrapRad(limited.theta - currentLoc.theta)};

    if (motionSuppressed) {
        s.stagedMutex.take();
        s.staged.delta = delta;
        s.staged.acceptedAtMs = pros::millis();
        s.staged.valid = true;
        s.stagedMutex.give();
        return true;
    }

    const Pose corrected = toAutumnPose(LocPose{limited.x, limited.y, currentLoc.theta});
    if (!s.odom->setPoseIfSeq(corrected, expectedSeq)) {
        return false;
    }
    s.resolvedPose.x = limited.x;
    s.resolvedPose.y = limited.y;
    return true;
}

bool tryGatedPlanarCorrection(ResolverState& s, LocPose correctionPose, Mat3 correctionCovariance, float dtScale,
                                bool motionSuppressed, bool turnSuppressed) {
    if (motionSuppressed || turnSuppressed || !isFiniteLocPose(correctionPose) ||
        !isFiniteMat3(correctionCovariance)) {
        return false;
    }
    const LocPose ekfPose = s.ekf.state();
    stripHeadingFromMeasurement(correctionPose, correctionCovariance, ekfPose.theta);
    const float nis = s.ekf.innovationNISPlanar(correctionPose, correctionCovariance);
    const float measurementPoseDelta = correctionPose.distance(ekfPose);
    const bool correctionReady = correctionCovariance.m[0][0] <= s.config.resolver.maxVarXY &&
                                 correctionCovariance.m[1][1] <= s.config.resolver.maxVarXY;
    const bool correctionClose = measurementPoseDelta <= s.config.resolver.maxMeasurementDeltaXY;
    if (!correctionReady || !correctionClose || nis > s.config.resolver.nisGate) {
        return false;
    }

    const LocPose ekfBefore = s.ekf.state();
    const Mat3 covBefore = s.ekf.covariance();
    const float trustedHeading = ekfPose.theta;
    s.ekf.update(correctionPose, correctionCovariance);
    LocPose ekfAfter = s.ekf.state();
    Mat3 covAfter = s.ekf.covariance();
    ekfAfter.theta = trustedHeading;
    covAfter.m[2][2] = s.ekf.covariance().m[2][2];
    s.ekf.reset(ekfAfter, covAfter);

    const LocPose target = s.ekf.state();
    const LocPose currentLoc = fromAutumnPose(s.odom->getPose());
    const float maxXY = s.config.resolver.maxCorrectionXY * dtScale;
    const LocPose limited = limitStep(currentLoc, target, maxXY, 0.0f, s.config.resolver.blend);
    if (!applyCorrectionToOdom(limited, s.lastSeq, motionSuppressed)) {
        s.ekf.reset(ekfBefore, covBefore);
        return false;
    }
    s.resolvedPose.theta = trustedHeading;
    return true;
}

void pollExtraPoseSources(ResolverState& s, float dtScale, bool motionSuppressed, bool turnSuppressed) {
    for (IPoseSource* source : s.extraSources) {
        if (source == nullptr) {
            continue;
        }
        const std::optional<PoseObservation> reading = source->latest();
        if (!reading.has_value()) {
            continue;
        }
        tryGatedPlanarCorrection(s, reading->pose, reading->covariance, dtScale, motionSuppressed, turnSuppressed);
    }
}

void resolverTask(void*) {
    auto& s = state();
    std::uint32_t lastMclMs = pros::millis();
    std::uint32_t lastLoopMs = pros::millis();
    s.lastActiveSensorMs = lastMclMs;

    while (s.odom != nullptr && gResolverRunning.load()) {
        const std::uint32_t loopNow = pros::millis();
        const float actualDt = static_cast<float>(loopNow - lastLoopMs) / 1000.0f;
        const float nominalDt = static_cast<float>(s.config.resolver.ekfPeriodMs) / 1000.0f;
        const float dtScale =
            (nominalDt > 0.0f) ? std::clamp(actualDt / nominalDt, kMinDtScale, kMaxDtScale) : 1.0f;
        lastLoopMs = loopNow;

        s.resetMutex.take();
        const bool applyReset = s.pendingReset;
        const LocPose resetPose = s.pendingResetPose;
        const std::uint32_t resetSeq = s.pendingResetSeq;
        s.pendingReset = false;
        s.resetMutex.give();
        if (applyReset) {
            resetFiltersInternal(resetPose);
            s.lastSeq = resetSeq;
        }

        const auto deltas = s.odom->getOdomDeltasSince(s.lastSeq);
        float angularRate = 0.0f;
        if (!deltas.empty()) {
            if (s.lastSeq != 0 && deltas.front().seq > s.lastSeq + 1) {
                const std::uint32_t gap = deltas.front().seq - s.lastSeq - 1;
                if (gap >= s.config.resolver.odomSeqGapResetThreshold) {
                    const auto snap = s.odom->getOdomSnapshot();
                    resetFiltersInternal(fromAutumnPose(snap.pose));
                } else {
                    Mat3 inflated = s.ekf.covariance();
                    const float scale = 1.0f + 0.15f * static_cast<float>(gap);
                    inflated.m[0][0] *= scale;
                    inflated.m[1][1] *= scale;
                    inflated.m[2][2] *= scale;
                    s.ekf.reset(s.ekf.state(), inflated);
                }
            }
            for (const OdomDelta& delta : deltas) {
                s.ekf.predict(delta);
                s.mcl.predict(delta);
                s.odomOnlyPose = predictPoseOnly(s.odomOnlyPose, delta);
                if (delta.dt > 1e-4f) {
                    angularRate = std::max(angularRate, std::fabs(delta.deltaTheta) / delta.dt);
                }
            }
            s.lastSeq = deltas.back().seq;
        }
        s.maxAngularRateSinceMcl = std::max(s.maxAngularRateSinceMcl, angularRate);

        const std::uint32_t now = pros::millis();
        if (now - lastMclMs >= s.config.resolver.mclPeriodMs) {
            s.mcl.setMeasurementPoseShift(0.0f, 0.0f);
            if (s.config.resolver.distanceSampleDelayMs > 0) {
                const float delaySec =
                    static_cast<float>(s.config.resolver.distanceSampleDelayMs) * 0.001f;
                const auto recent = s.odom->getRecentOdomDeltas(delaySec);
                LocPose delayed = s.odomOnlyPose;
                for (const OdomDelta& d : recent) {
                    OdomDelta inv{};
                    inv.localX = -d.localX;
                    inv.localY = -d.localY;
                    inv.deltaTheta = -d.deltaTheta;
                    delayed = predictPoseOnly(delayed, inv);
                }
                s.mcl.setMeasurementPoseShift(delayed.x - s.odomOnlyPose.x, delayed.y - s.odomOnlyPose.y);
            }
            const MCLMeasurement rawMeas = s.mcl.update();
            MCLMeasurement meas = rawMeas;
            if (rawMeas.activeSensors > 0) {
                s.lastActiveSensorMs = now;
            }
            if (!meas.valid) {
                if (s.lastMeasurement.valid) {
                    meas.pose = s.lastMeasurement.pose;
                    meas.covariance = s.lastMeasurement.covariance;
                } else {
                    meas.pose = s.ekf.state();
                    meas.covariance = makeInitialCovariance(s.config.resolver);
                }
                meas.confidence = 0.0f;
            }

            const bool sensorsStale = (now - s.lastActiveSensorMs) > s.config.resolver.sensorStaleMs;
            const bool turnSuppressed = s.maxAngularRateSinceMcl > kMclCorrectionMaxTurnRate;
            const bool motionSuppressed = gMotionSuppressed.load();
            const LocPose ekfPose = s.ekf.state();

            bool correctionAccepted = false;
            float nis = -1.0f;
            float measurementPoseDelta = 0.0f;
            std::uint32_t rejectMask = 0;

            LocPose correctionPose = rawMeas.pose;
            Mat3 correctionCovariance = rawMeas.covariance;
            if (rawMeas.valid && !motionSuppressed && s.maxAngularRateSinceMcl < kMclCorrectionMaxTurnRate) {
                correctionPose =
                    refineWithLocalGrid(correctionPose, ekfPose, correctionCovariance, s.ekf, s.config.resolver);
            }

            Mat3 ekfMeasurementCovariance = correctionCovariance;
            scaleMclPlanarMeasurementCovariance(ekfMeasurementCovariance,
                                                s.config.resolver.mclMeasurementCovarianceScale);

            if (rawMeas.valid && rawMeas.activeSensors >= 2) {
                stripHeadingFromMeasurement(correctionPose, ekfMeasurementCovariance, ekfPose.theta);
                nis = s.ekf.innovationNISPlanar(correctionPose, ekfMeasurementCovariance);
                measurementPoseDelta = correctionPose.distance(ekfPose);

                const bool candidateAgrees = s.haveCandidatePose &&
                                             correctionPose.distance(s.lastCandidatePose) <= kMclCandidateAgreementXY;
                s.candidateStableScans = candidateAgrees ? s.candidateStableScans + 1 : 1;
                s.lastCandidatePose = correctionPose;
                s.lastCandidateOdomOnlyPose = s.odomOnlyPose;
                s.haveCandidatePose = true;
            } else {
                s.candidateStableScans = 0;
                s.haveCandidatePose = false;
            }

            const bool correctionReady = rawMeas.valid && rawMeas.activeSensors >= s.config.resolver.minCorrectionSensors &&
                                         rawMeas.confidence >= s.config.resolver.minConfidence &&
                                         rawMeas.covariance.m[0][0] <= s.config.resolver.maxVarXY &&
                                         rawMeas.covariance.m[1][1] <= s.config.resolver.maxVarXY;
            const int requiredStable =
                rawMeas.activeSensors >= 3 ? kMclThreeSensorStableScans : kMclTwoSensorStableScans;
            const bool correctionStable = s.candidateStableScans >= requiredStable;
            const bool correctionClose =
                measurementPoseDelta <= s.config.resolver.maxMeasurementDeltaXY;

            if (!rawMeas.valid || rawMeas.activeSensors < 2) {
                rejectMask |= kRejectNoMeasurement;
            }
            if (turnSuppressed) {
                rejectMask |= kRejectTurnSuppressed;
            }
            if (sensorsStale) {
                rejectMask |= kRejectSensorsStale;
            }
            if (motionSuppressed) {
                rejectMask |= kRejectMotionSuppressed;
            }
            if (!correctionReady) {
                rejectMask |= kRejectReadiness;
            }
            if (!correctionStable) {
                rejectMask |= kRejectUnstableCandidate;
            }
            if (!correctionClose) {
                rejectMask |= kRejectPoseDelta;
            }
            if (correctionReady && nis > s.config.resolver.nisGate) {
                rejectMask |= kRejectNis;
            }

            if (!isFiniteLocPose(correctionPose) || !isFiniteMat3(ekfMeasurementCovariance)) {
                rejectMask |= kRejectReadiness;
            }
            if (rejectMask == 0) {
                const LocPose ekfBefore = s.ekf.state();
                const Mat3 covBefore = s.ekf.covariance();
                const float trustedHeading = ekfPose.theta;
                s.ekf.update(correctionPose, ekfMeasurementCovariance);
                LocPose ekfAfter = s.ekf.state();
                Mat3 covAfter = s.ekf.covariance();
                ekfAfter.theta = trustedHeading;
                covAfter.m[2][2] = s.ekf.covariance().m[2][2];
                s.ekf.reset(ekfAfter, covAfter);

                const LocPose target = s.ekf.state();
                const LocPose currentLoc = fromAutumnPose(s.odom->getPose());
                const float maxXY = s.config.resolver.maxCorrectionXY * dtScale;
                const LocPose limited =
                    limitStep(currentLoc, target, maxXY, 0.0f, s.config.resolver.blend);
                if (applyCorrectionToOdom(limited, s.lastSeq, motionSuppressed)) {
                    s.resolvedPose.theta = trustedHeading;
                    correctionAccepted = true;
                } else if (!motionSuppressed) {
                    s.ekf.reset(ekfBefore, covBefore);
                }
            }

            if (s.config.resolver.enableMclAliasRecovery && !correctionAccepted && rawMeas.valid &&
                rawMeas.activeSensors >= 2) {
                const ResolverConfig& fusion = s.config.resolver;
                LocPose rawPlanar = rawMeas.pose;
                Mat3 rawCovariance = rawMeas.covariance;
                stripHeadingFromMeasurement(rawPlanar, rawCovariance, ekfPose.theta);
                const float rawMclConsistencyNis = s.ekf.innovationNIS(rawPlanar, rawCovariance);
                const float rawMclPoseDelta = rawPlanar.distance(ekfPose);
                const float rawMclHeadingDelta = std::fabs(wrapRad(rawMeas.pose.theta - ekfPose.theta));
                const float rawMclOdomDelta = rawMeas.pose.distance(s.odomOnlyPose);
                const float essRatio = (s.config.mcl.numParticles > 0)
                                           ? (rawMeas.ess / static_cast<float>(s.config.mcl.numParticles))
                                           : 0.0f;

                const bool confidentWrongTrack =
                    rawMeas.confidence >= fusion.mclRecoveryMinConfidence &&
                    (rawMclConsistencyNis > fusion.nisGate * fusion.mclRecoveryNisMultiplier ||
                     ((rawMclPoseDelta > fusion.mclRecoveryMaxPoseDeltaXY ||
                       rawMclHeadingDelta > fusion.mclRecoveryMaxHeadingDelta) &&
                      (rawMeas.covariance.m[0][0] + rawMeas.covariance.m[1][1] >=
                       fusion.mclRecoveryMinCombinedVarXY)));

                const bool lowEssOdomAlias = essRatio < fusion.aliasRecoveryLowEssRatio &&
                                               s.candidateStableScans >= fusion.aliasRecoveryStableScans &&
                                               rawMclOdomDelta > fusion.aliasRecoveryMinOdomInnovationXY;

                if (confidentWrongTrack || lowEssOdomAlias) {
                    LocPose anchor = ekfPose;
                    bool globalSpread = lowEssOdomAlias;
                    const auto wallSolve =
                        solveDirectWallPose(s.config.field, ekfPose, s.config.sensors);
                    if (wallSolve.has_value() && wallSolve->valid) {
                        anchor = wallSolve->pose;
                        anchor.theta = ekfPose.theta;
                        globalSpread = false;
                    }
                    s.mcl.aliasRecoveryReseed(anchor, globalSpread);
                    meas.pose = anchor;
                    meas.covariance = makeInitialCovariance(fusion);
                    meas.confidence = 0.0f;
                    meas.valid = false;
                    meas.ess = 0.0f;
                    s.candidateStableScans = 0;
                    s.haveCandidatePose = false;
                }
            }

            s.lastMeasurement = meas;
            s.maxAngularRateSinceMcl = 0.0f;

            s.debugMutex.take();
            s.debug.resolvedPose = s.resolvedPose;
            s.debug.mclPose = meas.pose;
            s.debug.ekfPose = s.ekf.state();
            s.debug.mclConfidence = meas.confidence;
            s.debug.lastNis = nis;
            s.debug.activeSensors = rawMeas.activeSensors;
            s.debug.mclValid = rawMeas.valid;
            s.debug.correctionAccepted = correctionAccepted;
            s.debug.correctionRejectMask = rejectMask;
            s.debugMutex.give();

#if defined(AUTUMN_RESOLVER_TRACE)
            const Pose odomPose = s.odom->getPose();
            recordResolverTraceRow(ResolverTraceRow{
                now,
                static_cast<float>(to_inches(odomPose.x)),
                static_cast<float>(to_inches(odomPose.y)),
                s.ekf.state().x,
                s.ekf.state().y,
                meas.confidence,
                nis,
                rawMeas.activeSensors,
                rejectMask,
                correctionAccepted,
            });
#endif

            lastMclMs = now;
        }

        pollExtraPoseSources(s, dtScale, gMotionSuppressed.load(),
                             s.maxAngularRateSinceMcl > kMclCorrectionMaxTurnRate);

        const std::uint32_t period = std::max<std::uint32_t>(s.config.resolver.ekfPeriodMs, 1u);
        pros::delay(period);
    }
}

} // namespace

void Resolver::configure(const LocalizationConfig& config, Odometry& odom) {
    auto& s = state();
    s.config = config;
    s.odom = &odom;
    configured_ = true;
    odom_ = &odom;
    config_ = config;
}

void Resolver::setExtraPoseSources(const std::vector<IPoseSource*>& sources) {
    state().extraSources = sources;
}

void Resolver::start() {
    if (!configured_ || gResolverRunning.exchange(true)) {
        return;
    }
    const auto snap = odom_->getOdomSnapshot();
    resetFiltersInternal(fromAutumnPose(snap.pose));
    state().lastSeq = snap.seq;
    if (task == nullptr) {
        task = new pros::Task([] { resolverTask(nullptr); });
    }
}

void Resolver::stop() {
    gResolverRunning.store(false);
    if (task != nullptr) {
        pros::delay(config_.resolver.ekfPeriodMs + 5);
        delete task;
        task = nullptr;
    }
}

bool Resolver::isRunning() const { return gResolverRunning.load(); }

void Resolver::syncPose(Pose pose) {
    auto& s = state();
    s.resetMutex.take();
    s.pendingReset = true;
    s.pendingResetPose = fromAutumnPose(pose);
    if (odom_ != nullptr) {
        s.pendingResetSeq = odom_->getOdomSnapshot().seq;
    }
    s.resetMutex.give();
}

void Resolver::resetFilters(Pose pose) { syncPose(pose); }

void Resolver::setMotionCorrectionSuppressed(bool suppressed) { gMotionSuppressed.store(suppressed); }

bool Resolver::isMotionCorrectionSuppressed() const { return gMotionSuppressed.load(); }

void Resolver::requestBoundaryReanchor() { gBoundaryPending.store(true); }

void Resolver::clearBoundaryReanchor() { gBoundaryPending.store(false); }

bool Resolver::applyStagedBoundaryReanchor() {
    auto& s = state();
    if (!gBoundaryPending.exchange(false)) {
        return false;
    }
    s.stagedMutex.take();
    const StagedCorrection staged = s.staged;
    s.staged = {};
    s.stagedMutex.give();
    if (!staged.valid || odom_ == nullptr) {
        return false;
    }
    const Pose current = odom_->getPose();
    LocPose limited = fromAutumnPose(current);
    limited.x += staged.delta.x;
    limited.y += staged.delta.y;
    const LocPose currentLoc = fromAutumnPose(current);
    limited = limitStep(currentLoc, limited, config_.resolver.maxBoundaryCorrectionXY, 0.0f, 1.0f);
    const Pose corrected = toAutumnPose(LocPose{limited.x, limited.y, currentLoc.theta});
    const std::uint32_t seq = odom_->getOdomSnapshot().seq;
    return odom_->setPoseIfSeq(corrected, seq);
}

Pose Resolver::getResolvedPose() const {
    auto& s = state();
    s.debugMutex.take();
    const LocPose p = s.resolvedPose;
    s.debugMutex.give();
    return toAutumnPose(p);
}

ResolverDebug Resolver::getDebug() const {
    auto& s = state();
    s.debugMutex.take();
    const ResolverDebug copy = s.debug;
    s.debugMutex.give();
    return copy;
}

#if defined(AUTUMN_RESOLVER_TRACE)
std::size_t resolverTraceRowCount() { return gResolverTraceCount; }

void clearResolverTraceBuffer() {
    gResolverTraceHead = 0;
    gResolverTraceCount = 0;
}

std::string flushResolverTraceCsv() {
    std::ostringstream oss;
    oss << "=== LOCALIZATION TRACE CSV ===\n";
    oss << "time_ms,odom_x,odom_y,ekf_x,ekf_y,mcl_conf,nis,active_sensors,reject_mask,correction_accepted\n";
    const std::size_t n = gResolverTraceCount;
    const std::size_t start =
        n == 0 ? 0 : (gResolverTraceHead + kResolverTraceCapacity - n) % kResolverTraceCapacity;
    for (std::size_t i = 0; i < n; ++i) {
        const ResolverTraceRow& r = gResolverTraceRing[(start + i) % kResolverTraceCapacity];
        oss << r.timeMs << ',' << r.odomX << ',' << r.odomY << ',' << r.ekfX << ',' << r.ekfY << ',' << r.mclConf
            << ',' << r.nis << ',' << r.activeSensors << ',' << r.rejectMask << ',' << (r.correctionAccepted ? 1 : 0)
            << '\n';
    }
    oss << "=== END LOCALIZATION TRACE CSV ===\n";
    clearResolverTraceBuffer();
    return oss.str();
}
#endif

} // namespace autumn::localization