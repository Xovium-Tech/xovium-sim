#include "terrain_stream.hpp"
#include "xovium/terrain_frame.hpp"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <set>
#include <vector>

namespace xovium::view {
namespace {
namespace fs = std::filesystem;
using namespace dynamic_terrain;
static_assert(Grid::side == tile_side);

std::string name(Key k) { return std::to_string(k.x) + "_" + std::to_string(k.y); }

std::vector<fs::path> imagery(World& world, Key k, std::uint32_t& side) {
    const int zoom = world.config().zoom;
    for (int extra = std::min(2, 22-zoom); extra >= 0; --extra) {
        const int n = 1 << extra;
        std::vector<fs::path> paths;
        for (int y=0; y<n; ++y) for (int x=0; x<n; ++x) {
            auto path = world.imagery({k.x*n+x, k.y*n+y}, zoom+extra);
            if (!path.empty() && fs::file_size(path) > 0 && fs::file_size(path) <= 1024*1024)
                paths.push_back(path);
        }
        if (int(paths.size()) == n*n) {
            side = n;
            return paths;
        }
    }
    return {};
}

void write_grid(const fs::path& dir, World& reader, const Grid& grid, double datum) {
    const auto file = dir / (name(grid.key) + ".xvt");
    const auto tmp = dir / "tile.tmp";
    TileHeader header{tile_version, grid.key.x, grid.key.y, 0};
    std::vector<fs::path> images;
    try { images = imagery(reader, grid.key, header.image_side); }
    catch (const fs::filesystem_error& e) { std::cerr << "Terrain imagery: " << e.what() << '\n'; }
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

void TerrainStream::update(double n, double e) {
    const Key key = world_.key(n,e);
    if (key == last_) return;
    auto grid = world_.grid(key);
    {
        std::lock_guard lock(mutex_);
        pending_ = std::move(grid);
    }
    last_ = key;
    wake_.notify_one();
}

void TerrainStream::run(std::stop_token stop) try {
    World reader(world_.config()); // independent LRU for the surrounding tiles
    const int radius = std::min(reader.config().radius, 3);
    std::set<Key> active;
    for (;;) {
        std::shared_ptr<const Grid> center;
        {
            std::unique_lock lock(mutex_);
            wake_.wait(lock, [&] { return pending_ || stop.stop_requested(); });
            if (!pending_) return;
            center = std::move(pending_);
        }
        std::set<Key> next;
        std::ofstream manifest;
        manifest.exceptions(std::ios::failbit | std::ios::badbit);
        manifest.open(dir_/"index.tmp");
        manifest << "XVT1\n";
        for (int r = 0; r <= radius; ++r) {
            for (int y=-r; y<=r; ++y) for (int x=-r; x<=r; ++x) {
                if (std::max(std::abs(x),std::abs(y)) != r) continue;
                const Key k{center->key.x+x, center->key.y+y};
                if (!active.contains(k)) {
                    try {
                        auto grid = r == 0 ? center : reader.grid(k);
                        write_grid(dir_, reader, *grid, world_.datum());
                    } catch (const std::exception& e) {
                        std::cerr << "Terrain viewer " << name(k) << ": " << e.what() << '\n';
                        continue;
                    }
                }
                next.insert(k);
                manifest << name(k) << '\n';
            }
        }
        manifest.close();
        fs::rename(dir_/"index.tmp", dir_/"index");
        for (auto k : active) if (!next.contains(k)) fs::remove(dir_/(name(k)+".xvt"));
        active = std::move(next);
    }
} catch (const std::exception& e) {
    std::cerr << "Terrain publisher stopped: " << e.what() << '\n';
}
}
