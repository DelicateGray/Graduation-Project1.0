#pragma once

#include <cmath>

namespace rp_geometry {

struct Vec2 { double x, y; };

struct VehicleBox {
    double x, y;
    double c, s;
    double half_length, half_width;
    double extent_x, extent_y;

    VehicleBox(double px, double py, double yaw, double length, double width)
        : x(px), y(py), c(std::cos(yaw)), s(std::sin(yaw)), half_length(length/2),
          half_width(width/2), extent_x(half_length*std::fabs(c) + half_width*std::fabs(s)),
          extent_y(half_length*std::fabs(s) + half_width*std::fabs(c)) {}

    void corners(Vec2 out[4]) const {
        const double lx = half_length*c, ly = half_length*s;
        const double wx = -half_width*s, wy = half_width*c;
        out[0] = {x+lx+wx, y+ly+wy};
        out[1] = {x-lx+wx, y-ly+wy};
        out[2] = {x-lx-wx, y-ly-wy};
        out[3] = {x+lx-wx, y+ly-wy};
    }

    bool outside_straight_road(double half_width_road) const {
        return std::fabs(y) + extent_y > half_width_road;
    }
};

inline bool overlap(const VehicleBox &a, const VehicleBox &b) {
    const double dx = b.x - a.x, dy = b.y - a.y;
    if (std::fabs(dx) > a.extent_x + b.extent_x || std::fabs(dy) > a.extent_y + b.extent_y)
        return false;
    const double parallel = std::fabs(a.c*b.c + a.s*b.s);
    const double cross = std::fabs(a.c*b.s - a.s*b.c);
    return std::fabs(dx*a.c + dy*a.s) <= a.half_length + parallel*b.half_length + cross*b.half_width &&
           std::fabs(-dx*a.s + dy*a.c) <= a.half_width + cross*b.half_length + parallel*b.half_width &&
           std::fabs(dx*b.c + dy*b.s) <= b.half_length + parallel*a.half_length + cross*a.half_width &&
           std::fabs(-dx*b.s + dy*b.c) <= b.half_width + cross*a.half_length + parallel*a.half_width;
}

}  // namespace rp_geometry
