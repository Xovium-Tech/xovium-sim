#pragma once
#include "xovium/physics.hpp"
#include <memory>
#include <optional>

namespace xovium {
class Px4 {
    struct Link;
    std::unique_ptr<Link> link_;
public:
    Px4(int instance, bool (*interrupted)());
    ~Px4();
    unsigned session() const;
    std::optional<Controls> exchange(const Cessna& aircraft);
};
}
