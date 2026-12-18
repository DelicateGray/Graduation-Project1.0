#include "viewer_trace.hpp"
#include "mpc_preview.hpp"
#include <cmath>

namespace {
void number(std::ostream &out, double value) {
    if (std::isfinite(value)) out << value;
    else out << "null";
}

template<typename PointAt>
void path(std::ostream &out, int count, PointAt point_at) {
    out << '[';
    bool first = true;
    for (int i = 0; i < count; ++i) {
        const auto xy = point_at(i);
        if (!std::isfinite(xy[0]) || !std::isfinite(xy[1])) continue;
        if (!first) out << ',';
        out << '[' << xy[0] << ',' << xy[1] << ']';
        first = false;
    }
    out << ']';
}
}

void rp_sim::write_viewer_frame(std::ostream &out, const StepSample &s,
                                const rp_planner &planner, const rp_config &cfg) {
    out.precision(10);
    out << "{\"t\":" << s.t << ",\"ego\":[" << s.ego.x << ',' << s.ego.y << ','
        << s.ego.yaw << ',' << cfg.veh.length << ',' << cfg.veh.width << "],\"vx\":";
    number(out, s.ego.vx);
    out << ",\"rnorm\":";
    number(out, s.diag.rnorm_max);
    out << ",\"h\":";
    number(out, s.diag.h_min);
    out << ",\"plan_status\":" << s.plan_status << ",\"mpc\":";
    const auto mpc = (s.step_status == RP_OK || rp_plan_is_emergency(s.step_status)) && s.diag.solver_status == 0
        ? rp_core::last_mpc_path(planner) : rp_core::PreviewPath{};
    path(out, static_cast<int>(mpc.size()), [&](int i) { return mpc[i]; });
    out << ",\"plan\":";
    path(out, s.plan.n, [&](int i) {
        return std::array<double, 2>{s.plan.plan[i].x, s.plan.plan[i].y};
    });
    constexpr int stride = 2 * RP_PREDICTION_AGENTS;
    double pred[RP_MAX_HORIZON * stride]{};
    rp_get_last_prediction_slots(&planner, RP_PREDICTION_AGENTS, pred, nullptr);
    out << ",\"agents\":[";
    bool first = true;
    for (int a = 0; a < RP_PREDICTION_AGENTS; ++a) {
        const auto &car = s.obs.agents[a];
        if (!car.valid) continue;
        if (!first) out << ',';
        out << "{\"pose\":[" << car.x << ',' << car.y << ',' << car.yaw << ','
            << car.length << ',' << car.width << "],\"pred\":";
        path(out, cfg.mpc.N + 1, [&](int i) {
            return std::array<double, 2>{pred[stride*i + 2*a], pred[stride*i + 2*a + 1]};
        });
        out << '}';
        first = false;
    }
    out << "]}" << std::endl;  // 逐帧刷新，界面可在仿真结束前读取。
}
