#include "terrain_stream.hpp"
#include "xovium/terrain_frame.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
#include <set>
#include <vector>

namespace xovium::view {
namespace {
namespace fs = std::filesystem;
using namespace dynamic_terrain;
static_assert(Grid::side == tile_side);

std::string name(Key k) { return std::to_string(k.x) + "_" + std::to_string(k.y); }

std::vector<fs::path> imagery(World& world, Key k, std::uint32_t& side, std::uint32_t previous) {
    const int zoom = world.config().zoom;
    const int limit = world.config().imagery_zoom ? world.config().imagery_zoom : std::min(zoom+2,22);
    for (int extra = limit-zoom; extra >= 0; --extra) {
        const int n = 1 << extra;
        if (std::uint32_t(n) <= previous) break;
        std::vector<fs::path> paths;
        for (int i=0; i<n*n; ++i) {
            auto path = world.imagery({k.x*n+i%n, k.y*n+i/n}, zoom+extra);
            if (path.empty()) break;
            paths.push_back(path);
        }
        if (int(paths.size()) == n*n) {
            side = n;
            return paths;
        }
    }
    return {};
}

void write_grid(const fs::path& dir, const Grid& grid, double datum,
                const std::vector<fs::path>& images, std::uint32_t side) {
    const auto file = dir / (name(grid.key) + ".xvt");
    const auto tmp = dir / "tile.tmp";
    TileHeader header{tile_version, grid.key.x, grid.key.y, side};
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(tmp, std::ios::binary);
    auto write = [&](const auto& value) { out.write(reinterpret_cast<const char*>(&value), sizeof(value)); };
    write(header);
    write(grid.north);
    write(grid.east);
    std::array<float, Grid::side> row;
    for (int y=0; y<Grid::side; ++y) {
        for (int x=0; x<Grid::side; ++x) row[x] = float(grid.dem[y*Grid::side+x] - datum);
        write(row);
    }
    for (const auto& image : images) {
        std::ifstream in(image, std::ios::binary | std::ios::ate);
        const auto size = in.tellg();
        if (size <= 0 || size > 1024*1024) throw std::runtime_error("invalid terrain image size");
        in.seekg(0);
        std::vector<char> data(size);
        if (!in.read(data.data(), size)) throw std::runtime_error("cannot read terrain image");
        write(static_cast<std::uint32_t>(size));
        out.write(data.data(), size);
    }
    out.close();
    fs::rename(tmp, file);
}
}

TerrainStream::TerrainStream(World& world, fs::path dir) : world_(world), dir_(std::move(dir)) {
    if (!fs::create_directory(dir_)) throw std::runtime_error("choose a new terrain viewer directory");
    worker_ = std::jthread([this](std::stop_token token) { run(token); });
}

TerrainStream::~TerrainStream() {
    {
        std::lock_guard lock(mutex_);
        worker_.request_stop();
    }
    wake_.notify_one();
    // jthread joins before the mailbox or the world can be destroyed.
}

void TerrainStream::update(double n, double e, bool refresh) {
    const Key key = world_.key(n,e);
    if (key == last_ && !refresh) return;
    auto grid = world_.grid(key);
    {
        std::lock_guard lock(mutex_);
        pending_ = std::move(grid);
    }
    last_ = key;
    wake_.notify_one();
}

void TerrainStream::run(std::stop_token stop) try {
    using namespace std::chrono_literals;
    auto reader = world_.viewer(); // passive reader, no second network queue
    const int radius = std::min(reader.config().radius, 3);
    std::set<Key> active;
    std::map<Key, std::uint32_t> resolution;
    std::shared_ptr<const Grid> center;
    bool refresh = false;
    std::optional<std::chrono::steady_clock::time_point> finish_by;
    for (;;) {
        {
            std::unique_lock lock(mutex_);
            if (refresh) wake_.wait_for(lock, 100ms, [&] { return bool(pending_); });
            else wake_.wait(lock, [&] { return pending_ || stop.stop_requested(); });
            if (!pending_ && stop.stop_requested() && !refresh) return;
            if (pending_) center = std::move(pending_);
        }
        // Unpaced flights may finish before the last local transfers. Bound
        // the drain at shutdown so an unavailable imagery server cannot hang exit.
        if (stop.stop_requested() && !finish_by) finish_by = std::chrono::steady_clock::now() + 1500ms;
        // Check before reading files: a batch finishing during this pass
        // needs one more scan, even if the aircraft hasn't changed tiles.
        refresh = world_.loading() && (!finish_by || std::chrono::steady_clock::now() < *finish_by);
        std::set<Key> next;
        std::ofstream manifest;
        manifest.exceptions(std::ios::failbit | std::ios::badbit);
        manifest.open(dir_/"index.tmp");
        manifest << "XVT1\n";
        for (int r = 0; r <= radius; ++r) {
            for (int y=-r; y<=r; ++y) for (int x=-r; x<=r; ++x) {
                if (std::max(std::abs(x),std::abs(y)) != r) continue;
                const Key k{center->key.x+x, center->key.y+y};
                const bool published = active.contains(k);
                try {
                    // A late base texture or a complete higher-resolution
                    // mosaic can replace the material while the grid stays fixed.
                    const auto previous = published ? resolution.at(k) : 0U;
                    if (!previous || r <= 1) {
                        std::uint32_t side = 0;
                        const auto images = imagery(reader, k, side, previous);
                        if (!published || side) {
                            auto grid = r == 0 ? center : reader.grid(k);
                            write_grid(dir_, *grid, world_.datum(), images, side);
                            resolution[k] = side;
                        }
                    }
                } catch (const std::exception& e) {
                    if (!refresh) std::cerr << "Terrain viewer " << name(k) << ": " << e.what() << '\n';
                    if (!published) continue;
                }
                next.insert(k);
                manifest << name(k) << '\n';
            }
        }
        manifest.close();
        fs::rename(dir_/"index.tmp", dir_/"index");
        for (auto k : active) if (!next.contains(k)) {
            fs::remove(dir_/(name(k)+".xvt"));
            resolution.erase(k);
        }
        active = std::move(next);
    }
} catch (const std::exception& e) {
    std::cerr << "Terrain publisher stopped: " << e.what() << '\n';
}
}
