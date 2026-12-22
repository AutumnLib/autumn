#pragma once

namespace autumn {

class IScalarController {
public:
    virtual double calculate(double input) = 0;
    virtual void reset() {}
    virtual ~IScalarController() = default;
};

} // namespace autumn