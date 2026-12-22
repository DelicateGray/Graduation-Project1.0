#pragma once

#include "reference_line.hpp"
#include "risk_planner_api.h"
#include "vehicle_geometry.hpp"
#include <array>
#include <random>
#include <vector>

namespace rp_core {

struct RearTraffic;

/* 长时域运动规划器（对齐 long_horizon_planner.m + mcts_patent_plan.m + dp_patent_plan.m）。 */
class LongHorizonPlanner {
public:
    void init(const rp_config &cfg, const ReferenceLine *ref);
    void reset();

    /* 执行一次长时域规划：包含重采样至 0..T (61 点)、构建规划域风险地图、MCTS/DP/Lane 规划。 */
    rp_status plan(const rp_observation &obs,
                   const std::array<double, RP_MAX_PRED * RP_MAX_AGENTS * 2> &p2_xy,
                   const std::array<double, RP_MAX_AGENTS * 2> &p2_cur,
                   double p2_time,
                   rp_plan_output &out,
                   double &t_risk_ms_out,
                   double &t_plan_ms_out,
                   int &nodes_out);

private:
    struct MctsCtx {
        int root_lane = 0;
        int last_action = -1; /* -1 = 无历史，0..8 对应 AK..DR */
        bool lane_locked = false;
        double discount = 0.0;
        std::array<double, 3> direction_cost{}; // indexed by direction + 1
        int continuation_dir = 0;  // +1 left, -1 right, 0 normal costs
    };

    rp_status run_mcts(const double ego_sd_xy[6],
                  const std::vector<double> &os,
                  const std::vector<double> &od,
                  const std::vector<rp_geometry::VehicleBox> &boxes,
                  const std::vector<int> &active,
                  const RearTraffic &rear,
                  const double *grid, const double *xs, const double *ys,
                  const MctsCtx &ctx,
                  rp_plan_output &out, int &nodes_out);

    void run_dp(const double ego_sd_xy[6], const RearTraffic &rear,
                const double *grid, const double *xs, const double *ys,
                rp_plan_output &out, int &nodes_out) const;

    double query_risk(const double *grid, const double *xs, const double *ys,
                      double qx, double qy) const;

    rp_config cfg_{};
    const ReferenceLine *ref_ = nullptr;
    static constexpr int nv_use_ = RP_PREDICTION_AGENTS;
    int n_plan_ = 61;

    /* 换道冷却与记忆状态（对应 MATLAB 全局变量 last_lane_id / lane_is_changed 等） */
    bool has_last_lane_ = false;
    int last_lane_id_ = 0;
    int lane_is_changed_ = 0;
    int lane_change_reach_1s_ = 0;
    int semantic_control_seq_ = -1;
    // C: one-cycle intent, never a commitment to execute the second action.
    struct Intent {
        int origin = 0, target = 0, first_stage = 0, count = 0;
        double time = -1.0, gain = 0.0;
        std::array<int, RP_MAX_ACTIONS> sequence{};
    };
    Intent intent_{};
    int mobil_target_lane_ = 0;
    bool mobil_changing_ = false;

    /* 预分配风险网格与 MCTS 节点缓冲（零运行时堆分配） */
    std::vector<double> grid_;
    std::vector<double> xs_;
    std::vector<double> ys_;
    std::mt19937 rng_;

    /* Step 1 诊断用：当前规划时刻（只写日志） */
    double dbg_t_ = 0.0;
};

} // namespace rp_core
