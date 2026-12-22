#pragma once

namespace autumn {

struct ChassisVoltageCommand {
    double forwardMv = 0.0;
    double strafeMv = 0.0;
    double turnMv = 0.0;
};

struct ChassisVelocityCommand {
    double vxIps = 0.0;
    double vyIps = 0.0;
    double omegaRadps = 0.0;
};

} // namespace autumn