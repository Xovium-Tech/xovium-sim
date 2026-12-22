// Export observations from the production model. tools/validate.py computes the references.
#include "xovium/physics.hpp"
#include "cessna.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <stdexcept>

using namespace xovium;

int main() {
    std::cout << std::setprecision(17);
    for (int angle = -10; angle <= 12; ++angle) {
        const double a = angle * std::numbers::pi / 180.;
        const Vec direction{std::cos(a), 0, std::sin(a)};
        const Vec force = aerodynamic_loads(16. * direction, Vec::Zero(), {}, 1.2).force;
        std::cout << "lift," << angle << ',' << force.dot(Vec::UnitY().cross(direction)) << '\n'
                  << "drag," << angle << ',' << -force.dot(direction) << '\n';
    }
    for (int speed = 0; speed <= 45; ++speed) {
        auto axial = [speed](double throttle) {
            return aerodynamic_loads({double(speed), 0, 0}, Vec::Zero(), {0,0,0,throttle,true}, 1.2).force.x();
        };
        std::cout << "thrust," << speed << ',' << axial(1) - axial(0) << '\n';
    }
    Cessna step(500), rest(500);
    for (int i = 0; i < 250; ++i) {
        step.advance({.733, 0, 0, .733, true});
        const auto t = step.time_us() * 1e-6;
        std::cout << "servo," << t << ',' << step.applied().roll << '\n'
                  << "motor," << t << ',' << step.applied().throttle << '\n';
    }
    for (int i = 0; i < 500; ++i) {
        rest.advance({});
        if (rest.time_us() < 1000000) continue;
        if (rest.sensors().wheels_on_ground != 3) throw std::runtime_error("lost static contact");
        double depth = 0;
        for (const auto& wheel : cessna::gear)
            depth += (rest.state().position + rest.state().attitude * Eigen::Map<const Vec>(wheel)).z();
        std::cout << "gear," << rest.time_us()*1e-6 << ',' << 1750. * depth << '\n';
    }
}
