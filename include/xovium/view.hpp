#pragma once
// Shared by the simulator and UE on Linux. Only fixed-width values cross the boundary.
#include <cstdint>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace xovium::view {
constexpr std::uint64_t signature = 0x58564F5655450002ULL;
struct Frame {
    std::uint64_t version;
    std::int64_t time_us;
    double origin_ned[3]; // visual model origin (not CG), m
    double frd_to_ned[4]; // w, x, y, z
    double roll, pitch, yaw, throttle, propeller_rad, airspeed_mps;
    double agl_m;
};
static_assert(sizeof(Frame) == 128);

// Local file-backed shared memory. A reader never blocks the physics thread.
// The producer creates a fresh path for each session. A late viewer sees the latest pose.
class Channel {
    int fd_ = -1;
    Frame* frame_ = nullptr;
    bool writer_ = false;
public:
    Channel() = default;
    Channel(const Channel&) = delete;
    Channel& operator=(const Channel&) = delete;
    ~Channel() { close_file(); }
    void close_file() {
        if (frame_) ::munmap(frame_, sizeof(Frame));
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
        frame_ = nullptr;
    }
    bool open_file(const char* path, bool writer) {
        close_file();
        writer_ = writer;
        fd_ = ::open(path, O_CLOEXEC | O_NOFOLLOW | (writer ? O_CREAT|O_EXCL|O_RDWR : O_RDONLY), 0600);
        if (fd_ < 0) return false;
        struct stat info{};
        if ((writer && ::ftruncate(fd_, sizeof(Frame)) != 0) || ::fstat(fd_, &info) != 0 ||
            !S_ISREG(info.st_mode) || info.st_size != sizeof(Frame)) {
            close_file();
            return false;
        }
        void* mapping = ::mmap(nullptr, sizeof(Frame), writer ? PROT_READ|PROT_WRITE : PROT_READ, MAP_SHARED, fd_, 0);
        if (mapping == MAP_FAILED) { close_file(); return false; }
        frame_ = static_cast<Frame*>(mapping);
        return true;
    }
    bool connected() const { return frame_ != nullptr; }
    bool publish(const Frame& value) {
        if (!frame_ || !writer_ || ::flock(fd_, LOCK_EX|LOCK_NB) != 0) return false;
        *frame_ = value;
        ::flock(fd_, LOCK_UN);
        return true;
    }
    bool read(Frame& out) const {
        if (!frame_ || writer_ || ::flock(fd_, LOCK_SH|LOCK_NB) != 0) return false;
        out = *frame_;
        ::flock(fd_, LOCK_UN);
        return out.version == signature;
    }
};
}
