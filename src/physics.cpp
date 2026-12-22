#include "xovium/physics.hpp"
#include "cessna.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace xovium {
namespace {
constexpr double pi = std::numbers::pi;
constexpr double rad = pi / 180;
constexpr double spring = 1750, damper = 43;
const Vec weight_direction{0, 0, gravity};
const Vec cg = Eigen::Map<const Vec>(cessna::center);
const Eigen::Matrix3d inertia = Eigen::Map<const Eigen::Matrix3d>(&cessna::inertia[0][0]);
const Eigen::Matrix3d inv_inertia = inertia.inverse();

double symmetric(double x, double limit = 1) { return std::clamp(x, -limit, limit); }

Quat turn(const Vec& rates, double dt) {
    const double speed = rates.norm();
    if (speed < 1e-12) return Quat::Identity();
    return Quat(Eigen::AngleAxisd(speed * dt, rates / speed));
}

Controls filter(Controls current, Controls target, double dt) {
    if (!target.armed) target = {};
    auto servo = [dt](double from, double to, double tau, double rate) {
        return from + symmetric((to - from) * -std::expm1(-dt / tau), rate * dt);
    };
    return {servo(current.roll, symmetric(target.roll), .04, 8),
            servo(current.pitch, symmetric(target.pitch), .04, 8),
            servo(current.yaw, symmetric(target.yaw), .04, 8),
            servo(current.throttle, std::clamp(target.throttle, 0., 1.), .08, 4), target.armed};
}

// Spring, damper and friction at each wheel. Limit the combined tangential
// load by the normal reaction. No contact impulse is supplied by the viewer.
void gear_loads(const State& s, const Controls& c, Loads& loads) {
    for (int i = 0; i < 3; ++i) {
        const Vec arm = Eigen::Map<const Vec>(cessna::gear[i]);
        const double depth = s.position.z() + (s.attitude * arm).z();
        if (depth <= 0) continue;
        const Vec v = s.velocity + s.attitude * s.rates.cross(arm);
        const double normal = std::max(0., spring * depth + damper * v.z());
        Vec forward = s.attitude * Vec::UnitX();
        forward.z() = 0;
        if (forward.squaredNorm() < 1e-10) forward = Vec::UnitX();
        forward.normalize();
        if (i == 2) forward = Eigen::AngleAxisd(.32 * c.yaw, Vec::UnitZ()) * forward;
        const Vec right = Vec::UnitZ().cross(forward);
        const double drag = -.024 * normal * std::tanh(v.dot(forward) / .12);
        const double side = -.78 * normal * std::tanh(v.dot(right) / .35);
        const Vec body = s.attitude.conjugate() * (drag * forward + side * right - normal * Vec::UnitZ());
        loads.force += body;
        loads.moment += arm.cross(body);
    }
}
}

Air atmosphere(double altitude) {
    if (!std::isfinite(altitude) || altitude < -1000 || altitude > 20000)
        throw std::domain_error("altitude outside atmospheric model");
    const double temp = 288.15 - .0065 * std::min(altitude, 11000.);
    double pressure = 101325 * std::pow(temp / 288.15, gravity / (287.05 * .0065));
    if (altitude > 11000) pressure *= std::exp(-gravity * (altitude - 11000) / (287.05 * temp));
    return {pressure / (287.05 * temp), pressure, temp};
}

// Approximate RC coefficients adapted from Xovium's fixed-wing adapters.
// Air velocity is already relative to the wind and expressed in FRD.
Loads aerodynamic_loads(const Vec& v, const Vec& w, const Controls& c, double density) {
    constexpr double area = .45, span = 1.5, chord = .30;
    const double u = v.x(), speed = v.norm(), planar = std::hypot(u, v.z());
    const double alpha = planar > 1e-8 ? std::atan2(v.z(), u) : 0;
    const double beta = speed > 1e-8 ? std::asin(symmetric(v.y() / speed)) : 0;
    const double t = std::clamp((std::abs(alpha) / rad - 15) / 15, 0., 1.);
    const double stall = t*t*(3 - 2*t);
    const double cl = std::lerp(symmetric(.25 + 4.8*alpha, 1.4), 1.1*std::sin(2*alpha), stall);
    const double cd = .035 + .065*cl*cl + stall*1.1*std::pow(std::sin(alpha), 2) + .3*(1-std::cos(alpha));
    const double qs = .5 * density * speed * speed * area;
    Vec force = Vec::Zero();
    if (speed > 1e-8) force = -v * (qs * cd / speed);
    if (planar > 1e-8) force += Vec{v.z(), 0, -u} * (qs * cl / planar);
    force.y() += qs * (-.8*beta - .10*c.yaw);
    force.x() += 17 * c.throttle * std::clamp(1 - u / 40., 0., 1.);
    const Vec r = w / (2 * std::max(speed, 3.));
    Vec moment{span * (-.08*beta - .50*r.x()*span + .16*c.roll),
               chord * (.005 - .65*alpha - 8*r.y()*chord + .65*c.pitch),
               span * (.12*beta - .25*r.z()*span + .10*c.yaw)};
    return {force, qs * moment};
}

double Cessna::mass() { return cessna::mass; }
Vec Cessna::model_origin() const { return state_.position - state_.attitude * cg; }

Cessna::Cessna(int hz, Environment env) : env_(env) {
    if (hz != 250 && hz != 500 && hz != 1000)
        throw std::invalid_argument("physics rate must be 250, 500 or 1000 Hz");
    if (!env.wind_ned.allFinite() || !std::isfinite(env.latitude_deg) || std::abs(env.latitude_deg) > 85 ||
        !std::isfinite(env.longitude_deg) || std::abs(env.longitude_deg) > 180)
        throw std::invalid_argument("invalid environment");
    substeps_ = hz / 250;
    // Start at static equilibrium on the two main wheels and the nose wheel.
    const Vec main = Eigen::Map<const Vec>(cessna::gear[0]);
    const Vec nose = Eigen::Map<const Vec>(cessna::gear[2]);
    const double nose_load = -main.x() / (nose.x() - main.x()) * mass() * gravity;
    const double main_depth = (mass() * gravity - nose_load) / (2 * spring);
    const double pitch = (nose.z() - main.z() + main_depth - nose_load / spring) / (nose.x() - main.x());
    state_.attitude = Eigen::AngleAxisd(pitch, Vec::UnitY());
    state_.position.z() = main_depth - (state_.attitude * main).z();
    measure(state_.attitude.conjugate() * -weight_direction, Vec::Zero());
}

Cessna::Derivative Cessna::evaluate(const State& s, const Controls& c) const {
    const Air air = atmosphere(env_.altitude_m - s.position.z());
    const Vec v = s.attitude.conjugate() * (s.velocity - env_.wind_ned);
    Loads loads = aerodynamic_loads(v, s.rates, c, air.density);
    gear_loads(s, c, loads);
    return {weight_direction + s.attitude * loads.force / mass(),
            inv_inertia * (loads.moment - s.rates.cross(inertia * s.rates))};
}

void Cessna::advance(Controls input) {
    if (!std::isfinite(input.roll) || !std::isfinite(input.pitch) ||
        !std::isfinite(input.yaw) || !std::isfinite(input.throttle))
        throw std::invalid_argument("non-finite actuator command");
    Vec accel = Vec::Zero(), gyro = Vec::Zero();
    const double dt = 1e-6 * exchange_us / substeps_;
    for (int step = 0; step < substeps_; ++step) {
        // Explicit midpoint, with quaternion increments in the rotating frame.
        State& s = state_;
        const Derivative start = evaluate(s, applied_);
        const Controls halfway = filter(applied_, input, dt / 2);
        State mid{s.position + s.velocity * (dt / 2), s.velocity + start.acceleration * (dt / 2),
                  s.attitude * turn(s.rates, dt / 2), s.rates + start.angular * (dt / 2)};
        const Derivative slope = evaluate(mid, halfway);
        s.position += mid.velocity * dt;
        s.velocity += slope.acceleration * dt;
        s.rates += slope.angular * dt;
        s.attitude = (s.attitude * turn(mid.rates, dt)).normalized();
        applied_ = filter(halfway, input, dt / 2);
        propeller_rad_ = std::remainder(propeller_rad_ + 100 * halfway.throttle * dt, 2*pi);
        // Accumulate all samples in the exchange window, including contact forces.
        accel += mid.attitude.conjugate() * (slope.acceleration - weight_direction);
        gyro += mid.rates;
        if (!s.position.allFinite() || !s.velocity.allFinite() || !s.rates.allFinite() ||
            !s.attitude.coeffs().allFinite() || s.rates.norm() > 200 || s.velocity.norm() > 250)
            throw std::runtime_error("invalid flight state");
        if (s.position.z() > 0) throw std::runtime_error("airframe hit the runway");
    }
    time_us_ += exchange_us;
    measure(accel / substeps_, gyro / substeps_);
}

void Cessna::measure(Vec accel, Vec gyro) {
    const State& s = state_;
    const double altitude = env_.altitude_m - s.position.z();
    const Air air = atmosphere(altitude);
    const Vec v = s.attitude.conjugate() * (s.velocity - env_.wind_ned);
    const double axial = std::max(0., v.x());
    const double dynamic = .5 * air.density * axial * axial;
    constexpr double earth = 6378137;
    sensors_ = {accel, gyro, s.attitude.conjugate() * Vec{.215, .011, .427},
                env_.latitude_deg + s.position.x() / (earth * rad),
                env_.longitude_deg + s.position.y() / (earth * rad * std::cos(env_.latitude_deg * rad)),
                altitude, dynamic, v.norm(), std::sqrt(2 * dynamic / 1.225), air};
}

// A small demonstration controller for offline visualization and regression tests.
Controls demo(const Cessna& aircraft) {
    const auto& s = aircraft.state();
    const auto r = s.attitude.toRotationMatrix();
    const double pitch = std::asin(symmetric(-r(2, 0)));
    const double roll = std::atan2(r(2, 1), r(2, 2));
    const double speed = aircraft.sensors().true_mps;
    const double height = -s.position.z();
    const double climb = symmetric(.25 * (55 - height), 3.);
    const double bank = .30 * std::clamp((height - 15) / 10, 0., 1.);
    const double target = speed < 11 ? 0. : .02 + climb / 16 + .035*(climb + s.velocity.z());
    return {symmetric(1.3*(bank-roll) - .21*s.rates.x()),
            symmetric(1.65*(target-pitch) - .22*s.rates.y()), 0.,
            std::clamp(.24 + .12*(16-speed) + .09*climb, 0., 1.), true};
}
}
