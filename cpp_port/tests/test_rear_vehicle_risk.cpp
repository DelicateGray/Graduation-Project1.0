#include "rear_vehicle_risk.hpp"

#include <cmath>
#include <cstdio>

int main() {
    using rp_core::RearVehicleSample;
    using rp_core::rear_gap_risk;
    int failures = 0;
    auto check = [&](bool ok, const char* label) {
        if (!ok) {
            std::fprintf(stderr, "FAIL: %s\n", label);
            ++failures;
        }
    };
    auto near = [](double value, double expected) { return std::abs(value - expected) < 1e-12; };

    constexpr double lane = 3.5;
    constexpr double ego_s = 40.0;
    constexpr double ego_speed = 15.0;
    constexpr double ego_half_length = 2.2;
    auto risk = [&](const RearVehicleSample& rear, double target_d) {
        return rear_gap_risk(ego_s, ego_speed, ego_half_length, target_d, rear, lane);
    };

    RearVehicleSample rear{28.0, lane, 19.0, 2.8};
    // Center distance 12 m, bumper gap 7 m, closing speed 4 m/s.
    check(near(risk(rear, lane), std::exp(-1.0)), "net gap and time scale");
    check(near(risk(rear, 0.0), std::exp(-3.0)), "one lane separation");
    check(near(risk(rear, -lane), std::exp(-9.0)), "two lanes separation");
    rear.speed = ego_speed;
    check(near(risk(rear, lane), std::exp(-8.0)), "same speed uses closing-speed floor");
    rear.speed = ego_speed - 4.0;
    check(near(risk(rear, lane), std::exp(-8.0)), "receding rear vehicle");

    rear.speed = 19.0;
    rear.s = ego_s - 5.0;
    check(near(risk(rear, lane), 1.0), "longitudinal footprints touching");
    rear.s = ego_s + 1.0;
    check(near(risk(rear, lane), 1.0), "longitudinal footprints overlapping during a pass");
    rear.s = ego_s + 12.0;
    check(near(risk(rear, lane), std::exp(-8.0)), "overtaking vehicle opens a gap ahead");
    rear.speed = 11.0;
    check(near(risk(rear, lane), std::exp(-1.0)), "ego is now closing on the slower vehicle ahead");
    return failures ? 1 : 0;
}
