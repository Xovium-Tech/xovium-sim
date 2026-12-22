#pragma once
#include <cstdint>

namespace xovium::view {
// Local Linux format. Each .xvt contains this header, north[257], east[257]
// (double metres), up[257*257] (float metres, NW first, NE-SW diagonal),
// then image_side^2 compressed pictures prefixed with uint32 byte lengths.
constexpr std::uint32_t tile_version = 0x58565401;
constexpr int tile_side = 257;
struct TileHeader {
    std::uint32_t version;
    std::int32_t x, y;
    std::uint32_t image_side;
};
static_assert(sizeof(TileHeader) == 16);
}
