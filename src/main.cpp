#include "xovium/physics.hpp"
#include "xovium/view.hpp"
#ifdef XOVIUM_TERRAIN
#include "terrain_stream.hpp"
#endif
#ifdef XOVIUM_PX4
#include "px4.hpp"
#endif
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

namespace {
volatile std::sig_atomic_t stop = 0;
void interrupt(int) { stop = 1; }

struct Options {
    int hz = 500, instance = 0;
    double seconds = 0, speed = 1;
    bool px4 = false, terrain_offline = false;
    std::string csv, view, terrain, terrain_cache;
    xovium::Environment env;
};

template<class T> T number(const char* text) {
    std::string_view s(text);
    T result;
    auto parsed = std::from_chars(s.data(), s.data() + s.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != s.data()+s.size() || !std::isfinite(result))
        throw std::invalid_argument("invalid number: " + std::string(s));
    return result;
}

Options parse(int argc, char** argv) {
    Options o;
    bool demo_requested = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&] {
            if (++i >= argc) throw std::invalid_argument("missing value for " + arg);
            return argv[i];
        };
        if (arg == "--px4") o.px4 = true;
        else if (arg == "--demo") demo_requested = true;
        else if (arg == "--hz") o.hz = number<int>(next());
        else if (arg == "--seconds") o.seconds = number<double>(next());
        else if (arg == "--speed") o.speed = number<double>(next());
        else if (arg == "--instance") o.instance = number<int>(next());
        else if (arg == "--csv") o.csv = next();
        else if (arg == "--view-file") o.view = next();
        else if (arg == "--terrain-offline") o.terrain_offline = true;
        else if (arg == "--terrain-cache") {
            o.terrain_cache = next();
            if (o.terrain_cache.empty()) throw std::invalid_argument("missing terrain cache path");
        }
        else if (arg == "--terrain") {
            o.terrain = next();
            if (o.terrain.empty()) throw std::invalid_argument("missing terrain.json path");
        }
        else if (arg == "--wind") {
            for (int j = 0; j < 3; ++j) o.env.wind_ned[j] = number<double>(next());
        } else if (arg == "--help") {
            std::cout << "xovium-sim [--demo | --px4] [--instance 0..254] [--hz 250|500|1000]\n"
                         "  [--wind north east down] [--csv PATH] [--view-file NEW_PATH] [--terrain terrain.json]\n"
                         "  [--terrain-cache DIRECTORY] [--terrain-offline]\n"
                         "  [--seconds N (0 continuous)] [--speed N (0 unpaced)]\n";
            std::exit(0);
        } else throw std::invalid_argument("unknown option: " + arg);
    }
    if (o.terrain.empty() && (o.terrain_offline || !o.terrain_cache.empty()))
        throw std::invalid_argument("terrain cache options require --terrain");
    if (o.px4 && demo_requested) throw std::invalid_argument("select one controller");
    if (o.instance < 0 || o.instance > 254 || o.seconds < 0 || o.seconds > 86400 ||
        o.speed < 0 || o.speed > 1000 || (o.speed > 0 && o.speed < .01))
        throw std::invalid_argument("invalid instance, duration or speed");
    return o;
}

void publish(xovium::view::Channel& channel, const xovium::Cessna& aircraft) {
    const auto p = aircraft.model_origin();
    const auto& q = aircraft.state().attitude;
    const auto& c = aircraft.applied();
    channel.publish({xovium::view::signature, aircraft.time_us(), {p.x(), p.y(), p.z()},
                     {q.w(), q.x(), q.y(), q.z()}, c.roll, c.pitch, c.yaw, c.throttle,
                     aircraft.propeller_rad(), aircraft.sensors().true_mps, aircraft.sensors().agl});
}

void record(std::ostream& out, const xovium::Cessna& aircraft) {
    const auto& s = aircraft.state();
    const auto& c = aircraft.applied();
    const auto& m = aircraft.sensors();
    const auto& q = s.attitude;
    out << aircraft.time_us();
    auto vector = [&](const xovium::Vec& v) { out << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    vector(s.position);
    vector(s.velocity);
    out << ',' << q.w() << ',' << q.x() << ',' << q.y() << ',' << q.z();
    vector(s.rates);
    out << ',' << c.armed << ',' << c.roll << ',' << c.pitch << ',' << c.yaw << ',' << c.throttle;
    vector(m.specific_force);
    vector(m.gyro);
    out << ',' << m.true_mps << ',' << m.differential_pa << ',' << m.air.pressure_pa
        << ',' << m.ground_msl << ',' << m.agl << ',' << m.wheels_on_ground << ',' << m.altitude_m
        << ',' << m.latitude_deg << ',' << m.longitude_deg << '\n';
}
}

int main(int argc, char** argv) try {
    using namespace xovium;
    auto options = parse(argc, argv);
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
#ifdef XOVIUM_TERRAIN
    std::unique_ptr<dynamic_terrain::World> world;
    if (!options.terrain.empty()) {
        dynamic_terrain::StreamOptions stream;
        if (!options.terrain_cache.empty()) stream.cache = options.terrain_cache;
        stream.offline = options.terrain_offline;
        stream.imagery = !options.view.empty();
        stream.interrupted = [] { return stop != 0; };
        std::cout << "TERRAIN " << (stream.offline ? "offline" : "auto")
                  << (stream.imagery ? " DEM+IMG" : " DEM") << " cache=" << stream.cache << std::endl;
        world = std::make_unique<dynamic_terrain::World>(dynamic_terrain::load_config(options.terrain), stream);
        const auto& cfg = world->config();
        options.env.latitude_deg = cfg.latitude;
        options.env.longitude_deg = cfg.longitude;
        options.env.altitude_m = cfg.altitude;
        options.env.terrain = [&](double north, double east) {
            const auto hit = world->sample(north, east);
            return Ground{hit.height, Eigen::Map<const Vec>(hit.normal_ned.data())};
        };
        std::cout << "Dynamic Terrain z=" << cfg.zoom << " origin_msl=" << cfg.altitude
                  << " raw_dem=" << world->datum() << std::endl;
    }
#else
    if (!options.terrain.empty()) throw std::runtime_error("rebuild with dynamic-terrain-headless to use --terrain");
#endif
    Cessna plane(options.hz, options.env);
    std::ofstream csv;
    if (!options.csv.empty()) {
        if (std::filesystem::exists(options.csv))
            throw std::runtime_error("choose a new CSV file");
        csv.exceptions(std::ios::failbit | std::ios::badbit);
        csv.open(options.csv);
        csv << std::setprecision(15) << "time_us,n,e,d,vn,ve,vd,qw,qx,qy,qz,p,q,r,armed,aileron,elevator,"
            "rudder,throttle,ax,ay,az,gx,gy,gz,tas_mps,pitot_pa,pressure_pa,"
            "ground_msl_m,agl_m,wheels_on_ground,altitude_msl_m,latitude_deg,longitude_deg\n";
        record(csv, plane);
    }
    view::Channel viewer;
#ifdef XOVIUM_TERRAIN
    std::unique_ptr<view::TerrainStream> tiles;
#endif
    if (!options.view.empty()) {
        if (!viewer.open_file(options.view.c_str(), true))
            throw std::runtime_error("cannot create viewer file (choose a new path)");
#ifdef XOVIUM_TERRAIN
        if (world) {
            tiles = std::make_unique<view::TerrainStream>(*world, options.view + ".terrain");
            tiles->update(0, 0);
        }
#endif
        publish(viewer, plane);
    }
    std::cout << "Xovium RC Cessna " << Cessna::mass() << " kg, " << options.hz << " Hz, "
              << (options.px4 ? "PX4" : "demo") << std::endl;
#ifdef XOVIUM_PX4
    std::unique_ptr<Px4> link;
    if (options.px4) link = std::make_unique<Px4>(options.instance, [] { return stop != 0; });
#else
    if (options.px4) throw std::runtime_error("rebuild with PX4 MAVLink headers to use --px4");
#endif
    using Clock = std::chrono::steady_clock;
    auto epoch = Clock::now();
    const auto end = static_cast<std::int64_t>(std::ceil(options.seconds * 1e6));
    while (!stop && (!end || plane.time_us() < end)) {
        Controls input;
#ifdef XOVIUM_PX4
        if (link) {
            const auto previous = link->session();
            const auto controls = link->exchange(plane);
            if (!controls || stop) break;
            input = *controls;
            if (link->session() != previous && options.speed > 0) {
                // Keep the simulation timeline intact without replaying the outage at full speed.
                epoch = Clock::now() - std::chrono::microseconds(
                    static_cast<std::int64_t>(plane.time_us() / options.speed));
            }
        } else
#endif
            input = demo(plane);
        if (!plane.time_us()) epoch = Clock::now();
#ifdef XOVIUM_TERRAIN
        const double before = world ? world->wait_seconds() : 0.;
#endif
        plane.advance(input);
#ifdef XOVIUM_TERRAIN
        if (world) {
            const auto& p = plane.state().position;
            const bool changed = world->follow(p.x(), p.y());
            if (tiles) tiles->update(p.x(), p.y(), changed);
            // Don't replay a burst of catch-up steps after a mandatory DEM miss.
            const auto wait = std::chrono::duration<double>(world->wait_seconds() - before);
            epoch += std::chrono::duration_cast<Clock::duration>(wait);
        }
#endif
        if (viewer.connected()) publish(viewer, plane);
        if (csv.is_open()) record(csv, plane);
        if (plane.time_us() % 1000000 == 0 || (end && plane.time_us() >= end)) {
            std::cout << std::fixed << std::setprecision(3) << "SIM t=" << plane.time_us()*1e-6
                      << " height=" << -plane.state().position.z() << " tas=" << plane.sensors().true_mps
                      << " armed=" << input.armed << " throttle=" << plane.applied().throttle
                      << " agl=" << plane.sensors().agl << " ground_msl=" << plane.sensors().ground_msl
                      << " wheels=" << plane.sensors().wheels_on_ground << std::endl;
        }
        if (options.speed > 0)
            std::this_thread::sleep_until(epoch + std::chrono::microseconds(
                static_cast<std::int64_t>(plane.time_us() / options.speed)));
    }
    if (csv.is_open()) csv.close();
    return 0;
} catch (const std::exception& e) {
    std::cerr << "xovium-sim: " << e.what() << '\n';
    return 1;
}
