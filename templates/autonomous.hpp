#pragma once

#include "autumn/chassis/chassis.hpp"
#include "autumn/core/auton_routes.hpp"
#include "autumn/util/asset.hpp"
#include "config.hpp"

extern asset example_txt;

class TemplateAuto {
public:
    explicit TemplateAuto(autumn::Chassis& chassis) : chassis_(chassis) {}

    autumn::AutonRouteList getRoutes() {
        autumn::AutonRouteList routes;
        routes.add("Default", [this] { defaultAuto(); });
        routes.add("Skills", [this] { skillsAuto(); });
        return routes;
    }

private:
    void defaultAuto() {
        // Right-handed (clockwise) 24" box: +X then -Y then -X then +Y.
        chassis_.setPose(0, 0, 0);

        chassis_.moveToPoint(24, 0, 4000);
        chassis_.waitUntilDone();
        chassis_.turnToHeading(-90, 2000);
        chassis_.waitUntilDone();

        chassis_.moveToPoint(24, -24, 4000);
        chassis_.waitUntilDone();
        chassis_.turnToHeading(-180, 2000);
        chassis_.waitUntilDone();

        chassis_.moveToPoint(0, -24, 4000);
        chassis_.waitUntilDone();
        chassis_.turnToHeading(-270, 2000);
        chassis_.waitUntilDone();

        chassis_.moveToPoint(0, 0, 4000);
        chassis_.waitUntilDone();
        chassis_.turnToHeading(0, 2000);
        chassis_.waitUntilDone();
    }

    void skillsAuto() {
        chassis_.setPose(0, 0, 0);
        chassis_.follow(example_txt, 15, 6000, false);
        chassis_.waitUntilDone();
    }

    autumn::Chassis& chassis_;
};