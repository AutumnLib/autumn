#pragma once

#include <cmath>
#include "autumn/localization/odom_delta.hpp"
#include "autumn/localization/math.hpp"
namespace autumn::localization {

struct EKFConfig { // TUNE
        // Process noise (std dev)
        float processStdXY = 0.05f; // inches
        float processStdXYPerIn = 0.02f; // inches per inch traveled
        float processStdTheta = 0.01f; // radians
        float processStdThetaPerRad = 0.02f; // radians per radian rotated
        float processStdLateralPerRad = 0.0f; // inches of extra side uncertainty per radian turned
        float processStdLateralPerInRad = 0.0f; // inches of extra side uncertainty per inch-forward*radian-turn
        /** Max x/y variance (in^2). 0 disables the cap. */
        float maxVarXY = 0.0f;
        /** Max heading variance (rad^2). 0 disables the cap. */
        float maxVarTheta = 0.0f;
};

class EKF {
    public:
        void setConfig(const EKFConfig& cfg) { config_ = cfg; }

        void reset(const autumn::localization::LocPose& pose, const Mat3& covariance) {
            state_ = pose;
            P_ = covariance;
        }

        const autumn::localization::LocPose& state() const { return state_; }

        const Mat3& covariance() const { return P_; }

        void predict(const autumn::OdomDelta& delta);
        void update(const autumn::localization::LocPose& measurement, const Mat3& R);

        float innovationNIS(const autumn::localization::LocPose& measurement, const Mat3& R) const;
        /** NIS on (x,y) only — use when heading is not part of the measurement update. */
        float innovationNISPlanar(const autumn::localization::LocPose& measurement, const Mat3& R) const;
    private:
        EKFConfig config_ {};
        autumn::localization::LocPose state_ {0, 0, 0};
        Mat3 P_ = Mat3::identity(1.0f);
};
} // namespace autumn::localization
