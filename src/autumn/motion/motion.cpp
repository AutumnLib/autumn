#include "autumn/motion/motion.hpp"

#include "autumn/motion/motion_handler.hpp"

#include <utility>
#include <vector>

namespace autumn {

Motion::Motion(MotionFields fields, Odometry* externalOdometry)
    : fields_(std::move(fields)) {
    if (fields_.odometry) {
        ownedOdom_ = std::move(fields_.odometry);
        externalOdom_ = nullptr;
    } else {
        externalOdom_ = externalOdometry;
    }
}

Odometry& Motion::odometry() {
    if (ownedOdom_) {
        return *ownedOdom_;
    }
    return *externalOdom_;
}

const Odometry& Motion::odometry() const {
    if (ownedOdom_) {
        return *ownedOdom_;
    }
    return *externalOdom_;
}

IDrivetrain& Motion::drivetrain() { return *fields_.drivetrain; }

const IDrivetrain& Motion::drivetrain() const { return *fields_.drivetrain; }

IScalarController& Motion::lateral() { return *fields_.lateral; }

IScalarController& Motion::angular() { return *fields_.angular; }

localization::Resolver* Motion::resolver() { return fields_.resolver.get(); }

const localization::Resolver* Motion::resolver() const { return fields_.resolver.get(); }

MotionSettings Motion::settings() { return fields_.settings; }

void Motion::replaceSettings(MotionSettings settings) { fields_.settings = std::move(settings); }

void Motion::start() {
    if (started_) {
        return;
    }
    odometry().start();
    if (fields_.resolver) {
        std::vector<IPoseSource*> extraPtrs;
        extraPtrs.reserve(fields_.extraSources.size());
        for (const auto& source : fields_.extraSources) {
            extraPtrs.push_back(source.get());
        }
        fields_.resolver->setExtraPoseSources(extraPtrs);
        fields_.resolver->configure(fields_.resolver->config_, odometry());
        fields_.resolver->start();
        motion_handler::setResolver(fields_.resolver.get());
    }
    started_ = true;
}

void Motion::stop() {
    if (!started_) {
        return;
    }
    if (fields_.resolver) {
        motion_handler::setResolver(nullptr);
        fields_.resolver->stop();
    }
    odometry().stop();
    started_ = false;
}

Pose Motion::getPose() const {
    if (fields_.resolver && fields_.resolver->isRunning()) {
        return fields_.resolver->getResolvedPose();
    }
    return odometry().getPose();
}

} // namespace autumn