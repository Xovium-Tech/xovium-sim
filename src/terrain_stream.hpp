#pragma once
#include "dynamic_terrain/world.hpp"
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

namespace xovium::view {
// Single latest-centre mailbox. Only the optional publisher does imagery I/O.
class TerrainStream {
public:
    TerrainStream(dynamic_terrain::World& world, std::filesystem::path dir);
    ~TerrainStream();
    void update(double north, double east, bool refresh = false);
private:
    void run(std::stop_token stop);
    dynamic_terrain::World& world_;
    std::filesystem::path dir_;
    std::optional<dynamic_terrain::Key> last_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::shared_ptr<const dynamic_terrain::Grid> pending_;
    std::jthread worker_;
};
}
