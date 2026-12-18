#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace wsm::runtime {
namespace detail {
// Normalized cubic Bezier segments for Apple's continuous corner curve
// (CALayerCornerCurveContinuous, R = 1.0), from (1.52866483, 0) to (0, 1.52866483).
inline constexpr double kContinuousExtent = 1.52866483;

inline double eval_cubic(double a, double b, double c, double d, double t) {
    const double u = 1.0 - t;
    return u * u * u * a + 3.0 * u * u * t * b + 3.0 * u * t * t * c + t * t * t * d;
}

inline double continuous_corner_x(double y_norm) {
    if (y_norm <= 0.0) return kContinuousExtent;
    if (y_norm >= kContinuousExtent) return 0.0;
    struct Seg { double x0, y0, x1, y1, x2, y2, x3, y3; };
    static constexpr Seg kSegs[3] = {
        {1.52866483, 0.0,        1.08849323, 0.0,        0.86840689, 0.0,        0.63149399, 0.07491100},
        {0.63149399, 0.07491100, 0.37282392, 0.16906013, 0.16906013, 0.37282392, 0.07491100, 0.63149399},
        {0.07491100, 0.63149399, 0.0,        0.86840689, 0.0,        1.08849323, 0.0,        1.52866483},
    };
    for (const auto& s : kSegs) {
        if (y_norm >= s.y0 && y_norm <= s.y3) {
            double lo = 0.0, hi = 1.0;
            for (int i = 0; i < 18; ++i) {
                const double mid = 0.5 * (lo + hi);
                if (eval_cubic(s.y0, s.y1, s.y2, s.y3, mid) < y_norm) lo = mid;
                else hi = mid;
            }
            return eval_cubic(s.x0, s.x1, s.x2, s.x3, 0.5 * (lo + hi));
        }
    }
    return 0.0;
}
}  // namespace detail

// Clip premultiplied BGRA to macOS's continuous corner curve. The pixels outside
// a Mac window can belong to another app, so a desktop-colour key cannot identify
// its corners, and a plain circular arc leaves a dark backdrop crescent along the
// continuous squircle transition on macOS Tahoe.
inline void round_window_pixels(uint8_t* pixels, int width, int height, double radius) {
    if (!pixels || width <= 0 || height <= 0) return;
    const double max_r = (std::min(width, height) / 2.0) / detail::kContinuousExtent;
    radius = std::clamp(radius, 0.0, max_r);
    if (radius < 1.0) return;
    const int extent = std::min(static_cast<int>(std::ceil(radius * detail::kContinuousExtent)),
                                std::min(width, height) / 2);
    if (extent <= 0) return;

    // 4x vertical subpixel sampling along the corner curve for smooth anti-aliasing.
    std::vector<double> bx(static_cast<size_t>(extent) * 4);
    for (int i = 0; i < extent * 4; ++i) {
        const double y_sub = (i + 0.5) / 4.0;
        bx[static_cast<size_t>(i)] = radius * detail::continuous_corner_x(y_sub / radius);
    }

    for (int y = 0; y < extent; ++y) {
        const double b0 = bx[static_cast<size_t>(y) * 4 + 0];
        const double b1 = bx[static_cast<size_t>(y) * 4 + 1];
        const double b2 = bx[static_cast<size_t>(y) * 4 + 2];
        const double b3 = bx[static_cast<size_t>(y) * 4 + 3];
        const int x_end = std::min(extent, static_cast<int>(std::ceil(b0)) + 1);
        for (int x = 0; x < x_end; ++x) {
            const double c0 = std::clamp(x + 1.0 - b0, 0.0, 1.0);
            const double c1 = std::clamp(x + 1.0 - b1, 0.0, 1.0);
            const double c2 = std::clamp(x + 1.0 - b2, 0.0, 1.0);
            const double c3 = std::clamp(x + 1.0 - b3, 0.0, 1.0);
            const double coverage = 0.25 * (c0 + c1 + c2 + c3);
            if (coverage >= 1.0) break;
            const int xs[] = {x, width - 1 - x}, ys[] = {y, height - 1 - y};
            for (int yy : ys) for (int xx : xs) {
                auto p = pixels + (static_cast<size_t>(yy) * width + xx) * 4;
                for (int c = 0; c < 4; ++c) p[c] = static_cast<uint8_t>(p[c] * coverage + 0.5);
            }
        }
    }
}
}
