#pragma once

#include <array>
#include <cmath>

namespace rp_core {

// All lane crossings are expressed in road-relative Frenet d.
struct LaneTraversal {
    int lane = 0;
    int direction = 0;

    static int lane_at(double d, double width) {
        return d > 0.5 * width ? 1 : d < -0.5 * width ? -1 : 0;
    }

    bool advance(double d, double width) {
        // A point exactly on a line still belongs to the side we came from.
        if (std::fabs(d - lane * width) <= width * 0.5 + 1e-8) return true;
        const int next = lane_at(d, width);
        if (next == lane) return true;
        const int step = next > lane ? 1 : -1;
        if (direction && direction != step) return false;
        direction = step;
        lane = next;
        return true;
    }
};

struct MctsState {
    std::array<double, 4> pose{}; // Frenet s, d, world heading, speed
    double off_center_distance = 0.0; // longitudinal metres since last centered
    int action_direction = 0;
    unsigned charged_directions = 0; // local to this path and planning cycle
    LaneTraversal traversal{};
    double previous_lane_target = 0.0;
    int target_direction = 0;

    void start_lateral_path(double d, double width) {
        traversal.lane = LaneTraversal::lane_at(d, width);
        const double center = traversal.lane * width;
        // Ordinary recentering within the tracking tolerance carries no lane intention.
        previous_lane_target = std::fabs(d - center) <= 0.30 ? center : d;
    }

    bool accept_direction(int lateral) {
        if (!lateral) return true;
        if (action_direction && lateral != action_direction) return false;
        action_direction = lateral;
        return true;
    }

    bool accept_lane_target(double target) {
        if (target == previous_lane_target) return true;
        const int step = target > previous_lane_target ? 1 : -1;
        if (target_direction && target_direction != step) return false;
        target_direction = step;
        previous_lane_target = target;
        return true;
    }

    bool operator==(const MctsState& other) const {
        return pose == other.pose && charged_directions == other.charged_directions &&
            off_center_distance == other.off_center_distance &&
            action_direction == other.action_direction && traversal.lane == other.traversal.lane &&
            traversal.direction == other.traversal.direction && previous_lane_target == other.previous_lane_target &&
            target_direction == other.target_direction;
    }
};

} // namespace rp_core
