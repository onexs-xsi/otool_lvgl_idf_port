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

struct RectList {
    static constexpr uint8_t kMaxRects = 4;
    Rect items[kMaxRects]{};
    uint8_t count = 0;
    bool full = false;

    void clear() {
        count = 0;
        full = false;
    }

    bool empty() const { return count == 0 && !full; }

    void set_full(int32_t max_w, int32_t max_h) {
        if (max_w <= 0 || max_h <= 0) {
            clear();
            return;
        }
        items[0] = {0, 0, max_w - 1, max_h - 1};
        count = 1;
        full = true;
    }

    uint32_t total_pixels() const {
        uint32_t sum = 0;
        for (uint8_t i = 0; i < count; ++i) {
            sum += items[i].pixels();
        }
        return sum;
    }

    // Add a dirty rect into up to kMaxRects mutually disjoint aligned rects.
    // Merges overlapping/touching rects or pairs whose union adds <=25% area,
    // keeping separate bands (e.g., top-right pulse wave + bottom chart) disjoint.
    void add(Rect r, int32_t max_w, int32_t max_h, int32_t align = 16) {
        if (full || !r.valid() || max_w <= 0 || max_h <= 0) {
            return;
        }
        r = clamp_and_align(r, max_w, max_h, align);
        if (!r.valid()) {
            return;
        }
        if (r.x1 == 0 && r.y1 == 0 && r.x2 == max_w - 1 && r.y2 == max_h - 1) {
            set_full(max_w, max_h);
            return;
        }

        auto should_merge = [](const Rect& a, const Rect& b) -> bool {
            // Strictly overlapping rects must merge to avoid rotating pixels twice.
            const bool overlaps =
                (a.x1 <= b.x2 && b.x1 <= a.x2 &&
                 a.y1 <= b.y2 && b.y1 <= a.y2);
            if (overlaps) return true;
            // Non-overlapping rects merge only when union waste is smaller than
            // one PPA SRM setup (~50us ~= 2-8k px), never inflating a huge chart
            // to swallow a distant small box like the top-right pulse wave.
            const uint64_t u_px = unite(a, b).pixels();
            const uint64_t sum_px = uint64_t(a.pixels()) + uint64_t(b.pixels());
            const uint64_t waste = u_px > sum_px ? (u_px - sum_px) : 0;
            return waste <= 8192ULL;
        };

        auto absorb = [&](Rect candidate) {
            bool merged = true;
            while (merged) {
                merged = false;
                for (uint8_t i = 0; i < count; ++i) {
                    if (should_merge(items[i], candidate)) {
                        candidate = unite(items[i], candidate);
                        items[i] = items[--count];
                        merged = true;
                        break;
                    }
                }
            }
            if (count < kMaxRects) {
                items[count++] = candidate;
                return;
            }
            // Capacity exceeded: merge the pair among all kMaxRects+1 rects
            // with minimum wasted area, then re-coalesce any new overlaps.
            Rect all[kMaxRects + 1];
            for (uint8_t i = 0; i < kMaxRects; ++i) all[i] = items[i];
            all[kMaxRects] = candidate;
            uint8_t bi = 0, bj = 1;
            uint64_t best_waste = UINT64_MAX;
            for (uint8_t i = 0; i < kMaxRects + 1; ++i) {
                for (uint8_t j = i + 1; j < kMaxRects + 1; ++j) {
                    const uint64_t u_px = unite(all[i], all[j]).pixels();
                    const uint64_t s_px = uint64_t(all[i].pixels()) + uint64_t(all[j].pixels());
                    const uint64_t waste = u_px > s_px ? (u_px - s_px) : 0;
                    if (waste < best_waste) {
                        best_waste = waste;
                        bi = i;
                        bj = j;
                    }
                }
            }
            Rect combined = unite(all[bi], all[bj]);
            count = 0;
            for (uint8_t i = 0; i < kMaxRects + 1; ++i) {
                if (i == bi || i == bj) continue;
                items[count++] = all[i];
            }
            bool coalesced = true;
            while (coalesced) {
                coalesced = false;
                for (uint8_t i = 0; i < count; ++i) {
                    if (should_merge(items[i], combined)) {
                        combined = unite(items[i], combined);
                        items[i] = items[--count];
                        coalesced = true;
                        break;
                    }
                }
            }
            items[count++] = combined;
        };

        absorb(r);

        const uint64_t screen_px = uint64_t(max_w) * uint64_t(max_h);
        if (uint64_t(total_pixels()) * 100ULL >= screen_px * 75ULL) {
            set_full(max_w, max_h);
        }
    }

    void merge_from(const RectList& other, int32_t max_w, int32_t max_h, int32_t align = 16) {
        if (full || other.full) {
            set_full(max_w, max_h);
            return;
        }
        for (uint8_t i = 0; i < other.count; ++i) {
            add(other.items[i], max_w, max_h, align);
        }
    }
};

}  // namespace otool::ppa_rect
