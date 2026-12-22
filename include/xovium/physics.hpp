#pragma once
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <functional>

namespace xovium {
using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
constexpr double gravity = 9.80665;
constexpr std::int64_t exchange_us = 4000;

struct Air {
    double density, pressure_pa, temperature_k;
};
Air atmosphere(double altitude_m);

struct Ground {
    double height = 0; // UP relative to the local origin, metres
    Vec normal = -Vec::UnitZ(); // unit vector, outward in NED
};

struct Environment {
    Vec wind_ned = Vec::Zero();
    double altitude_m = 489.4;  // origin MSL
    double latitude_deg = 47.397742, longitude_deg = 8.545594;
    std::function<Ground(double north, double east)> terrain;
    Ground ground(const Vec& point) const {
        return terrain ? terrain(point.x(), point.y()) : Ground{};
    }
};

struct Controls {
    double roll = 0, pitch = 0, yaw = 0, throttle = 0;
    bool armed = false;
};

struct State {
    Vec position = Vec::Zero(); // centre of mass, world NED in metres
    Vec velocity = Vec::Zero(); // NED m/s
    Quat attitude = Quat::Identity(); // FRD -> NED
    Vec rates = Vec::Zero(); // FRD rad/s
};

struct Loads {
    Vec force, moment; // FRD N, N m about CG
};
Loads aerodynamic_loads(const Vec& air_velocity, const Vec& rates, const Controls&, double density);

struct Measurements {
    Vec specific_force, gyro, magnetic_gauss; // body FRD, m/s^2, rad/s, G
    double latitude_deg, longitude_deg, altitude_m;
    double differential_pa, true_mps, indicated_mps;
    Air air;
    double ground_msl, agl; // under the centre of mass
    int wheels_on_ground;
};

class Cessna {
public:
    explicit Cessna(int hz = 500, Environment env = {});
    // A frame consumes one held command and advances exactly 4 ms of simulated time.
    void advance(Controls input);
    const State& state() const { return state_; }
    const Controls& applied() const { return applied_; }
    const Measurements& sensors() const { return sensors_; }
    std::int64_t time_us() const { return time_us_; }
    double propeller_rad() const { return propeller_rad_; }
    Vec model_origin() const;
    static double mass();
private:
    struct Derivative { Vec acceleration, angular; };
    Derivative evaluate(const State& s, const Controls& actuators) const;
    void measure(Vec specific_force, Vec gyro);
    Environment env_;
    State state_;
    Controls applied_;
    Measurements sensors_{};
    std::int64_t time_us_ = 0;
    double propeller_rad_ = 0;
    int substeps_;
};
Controls demo(const Cessna& aircraft);
}
