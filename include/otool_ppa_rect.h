#pragma once

#include <algorithm>
#include <cstdint>

namespace otool::ppa_rect {

struct Rect {
    int32_t x1 = 0;
    int32_t y1 = 0;
    int32_t x2 = -1;
    int32_t y2 = -1;

    constexpr bool valid() const { return x2 >= x1 && y2 >= y1; }
    constexpr int32_t width() const { return valid() ? (x2 - x1 + 1) : 0; }
    constexpr int32_t height() const { return valid() ? (y2 - y1 + 1) : 0; }
    constexpr uint32_t pixels() const {
        return valid() ? static_cast<uint32_t>(width()) * static_cast<uint32_t>(height()) : 0u;
    }
};

inline Rect unite(const Rect& a, const Rect& b) {
    if (!a.valid()) return b;
    if (!b.valid()) return a;
    return {std::min(a.x1, b.x1), std::min(a.y1, b.y1),
            std::max(a.x2, b.x2), std::max(a.y2, b.y2)};
}

inline Rect clamp_and_align(const Rect& r, int32_t max_w, int32_t max_h, int32_t align = 16) {
    if (!r.valid() || max_w <= 0 || max_h <= 0) return {};
    int32_t x1 = std::clamp<int32_t>(r.x1, 0, max_w - 1);
    int32_t y1 = std::clamp<int32_t>(r.y1, 0, max_h - 1);
    int32_t x2 = std::clamp<int32_t>(r.x2, 0, max_w - 1);
    int32_t y2 = std::clamp<int32_t>(r.y2, 0, max_h - 1);
    if (x2 < x1 || y2 < y1) return {};
    if (align > 1) {
        x1 = (x1 / align) * align;
        y1 = (y1 / align) * align;
        x2 = std::min<int32_t>(max_w - 1, ((x2 / align) + 1) * align - 1);
        y2 = std::min<int32_t>(max_h - 1, ((y2 / align) + 1) * align - 1);
    }
    return {x1, y1, x2, y2};
}

// Map a logical sub-rectangle in (in_w x in_h) to its destination sub-rectangle
// under ESP32-P4 PPA SRM counterclockwise rotation (degrees = 0, 90, 180, 270).
inline Rect map_ccw(const Rect& in, int32_t in_w, int32_t in_h, int rotation_deg) {
    if (!in.valid()) return {};
    const int32_t bx = in.x1;
    const int32_t by = in.y1;
    const int32_t bw = in.width();
    const int32_t bh = in.height();
    switch (rotation_deg) {
    case 90: {
        // 90 deg CCW: (lx, ly) -> (ly, in_w - 1 - lx)
        const int32_t ox = by;
        const int32_t oy = in_w - bx - bw;
        return {ox, oy, ox + bh - 1, oy + bw - 1};
    }
    case 180: {
        // 180 deg CCW: (lx, ly) -> (in_w - 1 - lx, in_h - 1 - ly)
        const int32_t ox = in_w - bx - bw;
        const int32_t oy = in_h - by - bh;
        return {ox, oy, ox + bw - 1, oy + bh - 1};
    }
    case 270: {
        // 270 deg CCW (90 deg CW): (lx, ly) -> (in_h - 1 - ly, lx)
        const int32_t ox = in_h - by - bh;
        const int32_t oy = bx;
        return {ox, oy, ox + bh - 1, oy + bw - 1};
    }
    default:
        return in;
    }
}

}  // namespace otool::ppa_rect
