#include "plants/carsim_plant.hpp"
#include "fs_win.hpp"
#include "brake_supervisor.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

// A straight-line actuator experiment with the same imported channels and
// integration as the batch. The plant adapter archives the loaded CarSim deck.
int main(int argc, char **argv) {
    if (argc != 6) {
        std::cerr << "usage: carsim_brake_probe template out v0_kmh wheel_torque_Nm|closed duration_s\n";
        return 2;
    }
    const std::string out = argv[2];
    const double speed = std::stod(argv[3]) / 3.6;
    const std::string setting = argv[4];
    const bool closed = setting.compare(0, 6, "closed") == 0;
    const double step_torque = closed ? 0. : std::stod(argv[4]);
    const double duration = std::stod(argv[5]);
    if (speed <= 0 || step_torque > 0 || duration <= 1 || !rp_sim::ensure_directories(out)) return 2;
    rp_sim::CarSimPlant plant(argv[1], true);
    std::string err;
    if (!plant.init(0, 0, speed, 0.85, duration, out + "/plant", err)) {
        std::cerr << err << "\n";
        return 1;
    }
    std::ofstream trace(out + "/trace.csv");
    if (!trace) return 1;
    trace << "t_s,x_m,y_m,vx_mps,yaw_rad,torque_per_wheel_nm,holding\n" << std::setprecision(12);
    constexpr double dt = .025;
    rp_ego_state ego{};
    rp_ctrl_output ctrl{};
    rp_core::BrakeActuator actuator(setting.size() > 6 && closed ? std::stod(setting.substr(6))
                                                                 : rp_core::BrakeActuator::calibrated_torque_limit);
    if (!plant.step(0, ctrl, ego, err)) return 1;
    const int steps = static_cast<int>(std::lround(duration / dt));
    for (int k = 0; k <= steps; ++k) {
        const double t = k * dt;
        bool holding = false;
        const double torque = t < 1. ? 0. : (closed ? actuator.torque(ego.vx, dt, holding) : step_torque);
        for (int wheel = 1; wheel <= 4; ++wheel) ctrl.u[wheel] = torque;
        trace << t << ',' << ego.x << ',' << ego.y << ',' << ego.vx << ',' << ego.yaw << ',' << torque << ',' << holding << '\n';
        if (k < steps && !plant.step((k + 1) * dt, ctrl, ego, err)) {
            std::cerr << err << "\n";
            return 1;
        }
    }
    plant.close(duration);
    return 0;
}
