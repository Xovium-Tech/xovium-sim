// Fixed-wing PX4 SITL adapter. MAVLink units and channel mapping follow
// Xovium's ue_px4 bridge (see px4/LICENSE). All sockets are loopback-only.
#include "px4.hpp"
#include <common/mavlink.h>
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <iostream>
#include <limits>
#include <numbers>
#include <random>
#include <system_error>
#include <vector>

namespace xovium {
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
void require(int result, const char* message) {
    if (result < 0) throw std::system_error(errno, std::generic_category(), message);
}
bool ready(int fd, short events, Clock::time_point deadline) {
    while (Clock::now() < deadline) {
        pollfd p{fd, events, 0};
        auto timeout = std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now()).count();
        const int n = ::poll(&p, 1, static_cast<int>(std::max<std::int64_t>(0, timeout)));
        if (n < 0 && errno == EINTR) continue;
        require(n, "PX4 poll");
        if (n == 0) return false;
        if (p.revents & events) return true;
        throw std::runtime_error("PX4 disconnected");
    }
    return false;
}

template<class T> T integer(double x) {
    return static_cast<T>(std::clamp(std::round(x), double(std::numeric_limits<T>::lowest()),
                                     double(std::numeric_limits<T>::max())));
}
}

struct Px4::Link {
    int server = -1, fd = -1;
    mavlink_status_t tx{}, rx{};
    mavlink_message_t parser{};
    std::uint64_t stamp = 1000000;
    bool started = false;
    std::mt19937 rng{7421};
    std::normal_distribution<double> gaussian{0., 1.};
    std::vector<std::uint8_t> bytes;

    ~Link() {
        if (fd >= 0) ::close(fd);
        if (server >= 0) ::close(server);
    }

    void send_sensors(const Cessna& aircraft) {
        const auto& s = aircraft.state();
        const auto& m = aircraft.sensors();
        mavlink_message_t msg{};
        bytes.clear();
        auto append = [&] {
            std::uint8_t buf[MAVLINK_MAX_PACKET_LEN];
            const auto n = mavlink_msg_to_send_buffer(buf, &msg);
            bytes.insert(bytes.end(), buf, buf+n);
        };
        if (stamp % 1000000 == 0) {
            mavlink_msg_heartbeat_pack_status(1, 200, &tx, &msg, MAV_TYPE_GENERIC,
                MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
            append();
        }
        const auto lat = integer<int32_t>(m.latitude_deg * 1e7), lon = integer<int32_t>(m.longitude_deg * 1e7);
        const auto alt = integer<int32_t>(m.altitude_m * 1000);
        const auto vn = integer<int16_t>(s.velocity.x()*100), ve = integer<int16_t>(s.velocity.y()*100);
        const auto vd = integer<int16_t>(s.velocity.z()*100);
        if (stamp % 100000 == 0) {
            const double speed = s.velocity.head<2>().norm();
            const auto course = speed < .1 ? 65535 :
                (int(std::round(std::atan2(s.velocity.y(), s.velocity.x())*18000/std::numbers::pi))+36000)%36000;
            mavlink_msg_hil_gps_pack_status(1, 200, &tx, &msg, stamp, 3, lat, lon, alt, 30, 50,
                integer<uint16_t>(speed*100), vn, ve, vd, course, 16, 0, 0);
            append();
        }
        if (stamp % 20000 == 0) {
            const auto& q = s.attitude;
            const float att[]{float(q.w()), float(q.x()), float(q.y()), float(q.z())};
            const Vec mg = (m.specific_force + q.conjugate()*Vec(0,0,gravity)) * (1000/gravity);
            mavlink_msg_hil_state_quaternion_pack_status(1, 200, &tx, &msg, stamp, att,
                s.rates.x(), s.rates.y(), s.rates.z(), lat, lon, alt, vn, ve, vd,
                integer<uint16_t>(m.indicated_mps*100), integer<uint16_t>(m.true_mps*100),
                integer<int16_t>(mg.x()), integer<int16_t>(mg.y()), integer<int16_t>(mg.z()));
            append();
        }
        // Seeded 1 Pa RMS measurement noise, leaving ground truth unchanged.
        const double noise = gaussian(rng);
        const double alt_baro = m.altitude_m - 287.05*m.air.temperature_k/gravity*std::log1p(noise/m.air.pressure_pa);
        const Vec& a = m.specific_force;
        const Vec& w = m.gyro;
        // Do not quantize a stationary magnetometer to one repeated reading.
        const Vec b = m.magnetic_gauss + .0005 * Vec{gaussian(rng), gaussian(rng), gaussian(rng)};
        mavlink_msg_hil_sensor_pack_status(1, 200, &tx, &msg, stamp, a.x(), a.y(), a.z(),
            w.x(), w.y(), w.z(), b.x(), b.y(), b.z(), (m.air.pressure_pa + noise)/100,
            m.differential_pa/100, alt_baro, m.air.temperature_k-273.15, 0x1FFF, 0);
        append();
        auto deadline = Clock::now() + 5s;
        for (size_t offset = 0; offset < bytes.size();) {
            if (!ready(fd, POLLOUT, deadline)) throw std::runtime_error("PX4 send timed out");
            const auto n = ::send(fd, bytes.data()+offset, bytes.size()-offset, MSG_NOSIGNAL);
            if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
            require(n, "PX4 send");
            if (!n) throw std::runtime_error("PX4 closed the link");
            offset += n;
        }
    }

    bool receive(Clock::time_point deadline, Controls& result) {
        while (ready(fd, POLLIN, deadline)) {
            std::uint8_t buffer[4096];
            const auto n = ::recv(fd, buffer, sizeof(buffer), 0);
            if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
            require(n, "PX4 receive");
            if (!n) throw std::runtime_error("PX4 closed the link");
            bool found = false;
            for (int i = 0; i < n; ++i) {
                mavlink_message_t msg{};
                mavlink_status_t status{};
                if (mavlink_frame_char_buffer(&parser, &rx, buffer[i], &msg, &status) != MAVLINK_FRAMING_OK ||
                    msg.msgid != MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS) continue;
                mavlink_hil_actuator_controls_t controls{};
                mavlink_msg_hil_actuator_controls_decode(&msg, &controls);
                if (controls.time_usec < stamp) continue;
                if (!(controls.flags & 1)) throw std::runtime_error("PX4 lockstep required");
                for (int j = 0; j < 4; ++j)
                    if (!std::isfinite(controls.controls[j])) throw std::runtime_error("invalid PX4 control");
                result = {};
                if (controls.mode & MAV_MODE_FLAG_SAFETY_ARMED)
                    result = {controls.controls[0], controls.controls[1], controls.controls[2], controls.controls[3], true};
                found = true;
            }
            if (found) return true;
        }
        return false;
    }
};

Px4::Px4(int instance) : link_(std::make_unique<Link>()) {
    auto& l = *link_;
    const int port = 4560 + instance;
    const int on = 1;
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    l.server = ::socket(AF_INET, SOCK_STREAM|SOCK_CLOEXEC, 0);
    require(l.server, "socket");
    require(::setsockopt(l.server, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on), "reuse address");
    require(::bind(l.server, reinterpret_cast<sockaddr*>(&addr), sizeof addr), "bind");
    require(::listen(l.server, 1), "listen");
    std::cout << "LISTENING 127.0.0.1:" << port << std::endl;
    if (!ready(l.server, POLLIN, Clock::now()+60s)) throw std::runtime_error("PX4 connection timeout");
    l.fd = ::accept4(l.server, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
    require(l.fd, "accept");
    require(::setsockopt(l.fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on), "TCP_NODELAY");
}
Px4::~Px4() = default;

Controls Px4::exchange(const Cessna& aircraft) {
    auto& l = *link_;
    const auto startup = Clock::now() + std::chrono::seconds(30);
    Controls out;
    do {
        l.send_sensors(aircraft);
        const bool got = l.receive(Clock::now() + (l.started ? std::chrono::milliseconds(5000) :
                                                                std::chrono::milliseconds(4)), out);
        l.stamp += exchange_us;
        if (got) {
            if (!l.started) std::cout << "PX4 LOCKSTEP 250 Hz" << std::endl;
            l.started = true;
            return out;
        }
        // Advance only the boot clock while PX4 starts its first control task.
        if (l.started) throw std::runtime_error("PX4 actuator timeout");
    } while (Clock::now() < startup);
    throw std::runtime_error("PX4 bootstrap timeout");
}
}
