#include "xovium/physics.hpp"
#include "xovium/view.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace xovium;

namespace {
void check(bool valid, const char* message) {
    if (!valid) throw std::runtime_error(message);
}
template<class F> void reject(F f) {
    try { f(); } catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("invalid input accepted");
}
void air_test() {
    const Air sea = atmosphere(0), mountain = atmosphere(3000);
    check(std::abs(sea.density - 1.225) < .001 && std::abs(mountain.density - .9091) < .001,
          "ISA density");
    const auto lift = [](Air a) {
        return -aerodynamic_loads({15,0,0}, Vec::Zero(), {}, a.density).force.z();
    };
    check(std::abs(lift(sea)/lift(mountain) - sea.density/mountain.density) < 1e-12, "density coupling");
    for (double alpha = -1.5; alpha <= 1.5; alpha += .05) {
        Vec v{15*std::cos(alpha), 3, 15*std::sin(alpha)};
        auto load = aerodynamic_loads(v, Vec::Zero(), {}, sea.density);
        check(load.force.allFinite() && load.force.dot(v) <= 0, "drag must dissipate energy");
    }
    Environment env;
    env.wind_ned = Vec{-5,0,0};
    Cessna plane(500, env);
    auto m = plane.sensors();
    const double pitot = -(plane.state().attitude.inverse() * env.wind_ned).x();
    check(std::abs(m.true_mps-5) < 1e-9 && std::abs(m.differential_pa-.5*m.air.density*pitot*pitot)<1e-9,
          "axial relative airspeed");
    for (int i=0; i<10; ++i) plane.advance({});
    check(plane.state().velocity.x() < -.001, "wind did not reach dynamics");
}
void control_test() {
    auto load = [](Controls c) {
        return aerodynamic_loads({16,0,0}, Vec::Zero(), c, 1.2);
    };
    check(load({.5,0,0,0,true}).moment.x()>0, "aileron");
    check(load({0,.5,0,0,true}).moment.y()>load({}).moment.y(), "elevator");
    check(load({0,0,.5,0,true}).moment.z()>0, "rudder");
    Cessna plane;
    plane.advance({1,1,1,1,false});
    check(plane.applied().throttle==0 && plane.applied().roll==0, "disarmed drive");
    plane.advance({2,-2,2,2,true});
    check(plane.applied().throttle > 0 && plane.applied().throttle <= .01601 &&
          plane.applied().roll <= .03201, "actuator rate limit");
    reject([&] { plane.advance({0, std::numeric_limits<double>::quiet_NaN()}); });
    reject([] { Cessna invalid(499); });
}

Vec flight(int hz) {
    Cessna plane(hz);
    for (int i=0; i<2500; ++i) plane.advance({});
    const auto& s = plane.state();
    check(std::abs(plane.mass() - 1.67) < 1e-5, "assembled all-up mass");
    check(s.velocity.norm()<1e-6 && s.position.z() < -.13 && s.position.z() > -.15, "rest on gear");
    check(std::abs(plane.sensors().specific_force.norm()-gravity)<1e-6, "stationary IMU");
    for (int i=0; i<15000; ++i) {
        plane.advance(demo(plane));
        check(std::abs(s.attitude.norm()-1)<1e-12, "unit quaternion");
        if (i > 2500) check(-s.position.z() > 20, "sustained flight");
    }
    check(plane.time_us()==70000000, "simulation clock drift");
    check(std::abs(-s.position.z()-55)<1 && std::abs(s.velocity.norm()-16)<1, "orbit");
    std::cout << hz << " Hz position " << s.position.transpose() << '\n';
    return s.position;
}
}
int main() try {
    air_test();
    control_test();
    const Vec low = flight(250), mid = flight(500), high = flight(1000);
    check((low-high).norm() < .02 && (mid-high).norm() < .02, "substep convergence");
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
}
