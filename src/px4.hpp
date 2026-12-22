#pragma once
#include "xovium/physics.hpp"
#include <memory>

namespace xovium {
class Px4 {
    struct Link;
    std::unique_ptr<Link> link_;
public:
    explicit Px4(int instance);
    ~Px4();
    Controls exchange(const Cessna& aircraft);
};
}
