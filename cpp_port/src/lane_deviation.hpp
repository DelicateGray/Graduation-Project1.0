#pragma once

#include <algorithm>
#include <cmath>

namespace rp_core {

// Centerlines available to the three-lane motion primitives. A narrower road may
// exclude the two outer centers when the vehicle would not fit there.
class LaneDeviation {
public:
    static constexpr double distance_scale_m = 10.0;

    LaneDeviation(double width, double road_half_width, double vehicle_width)
        : width_(width),
          outer_lanes_(width > 0.0 && width + vehicle_width * 0.5 <= road_half_width),
          band_(outer_lanes_ ? std::min(0.30, width * 0.25) : 0.30) {}

    double nearest_error(double d) const {
        if (!outer_lanes_) return std::fabs(d);
        return std::min(std::fabs(d), std::fabs(std::fabs(d) - width_));
    }

    // D is forward longitudinal distance since leaving the last center band.
    // Interpolate the band crossing within this sample. This also handles an
    // entire band crossing between samples and is shared by tree and vehicle.
    double advance(double distance, double ds, double from_d, double to_d, double end_error) const {
        if (end_error <= band_) return 0.0;
        ds = std::max(0.0, ds);
        const double sign = to_d >= from_d ? 1.0 : -1.0;
        const double start = sign * from_d;
        const double end = sign * to_d;
        if (end > start) {
            // In the direction of travel, use the last band that was exited.
            const int last_lane = outer_lanes_ ? 1 : 0;
            for (int i = last_lane; i >= -last_lane; --i) {
                const double exit = i * width_ + band_;
                if (exit <= end && exit >= start)
                    return ds * ((end - exit) / (end - start));
            }
        }
        return distance + ds;
    }

    static double cost(double nearest_error, double distance, double reference_error) {
        // Retain the external reference weight in every lane. Each additional
        // distance_scale_m off center adds one base unit of centering weight.
        return nearest_error * nearest_error * (1.0 + distance / distance_scale_m) +
               reference_error * reference_error;
    }

private:
    double width_;
    bool outer_lanes_;
    double band_;
};

} // namespace rp_core
