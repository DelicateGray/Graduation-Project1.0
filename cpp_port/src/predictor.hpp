#pragma once

#include "risk_planner_api.h"
#include <array>
#include <deque>
#include <random>
#include <vector>

namespace rp_core {

/* 预测模块（对齐 prediction_provider.m + vehicletrajectorypredictor.m）：
 * - 每 pred_dt (0.05 s) 刷新一次 61 点未来轨迹 P2；
 * - 按求解器的 mpc_Ts 线性插值对齐到 N+1 点控制域轨迹 P1；
 * - 支持 External(Oracle/Ch5网络) / CV / 内置 LSTM，及 iid/drift/delay/hold 误差注入。
 */
class Predictor {
public:
    void init(const rp_config &cfg);
    void reset();

    /* 返回本步是否刷新了 P2（用于统计预测耗时）；结果写入 p1_51x6 (51*3*2) 与 p2_61x6 (61*3*2)。 */
    void step(const rp_observation &obs,
              std::array<double, RP_MAX_HORIZON * RP_MAX_AGENTS * 2> &p1_out,
              std::array<double, RP_MAX_PRED * RP_MAX_AGENTS * 2> &p2_out,
              std::array<double, RP_MAX_AGENTS * 2> &p2_cur_out,
              double &p2_time_out,
              bool &refreshed_out);

    int active_agents() const { return nv_use_; }

private:
    struct RawPredSnapshot {
        double t = 0.0;
        std::vector<double> px; /* [Np * nv] */
        std::vector<double> py; /* [Np * nv] */
        std::vector<double> cur_x;
        std::vector<double> cur_y;
    };

    struct CvSample {
        double t = 0.0;
        double x[RP_MAX_AGENTS]{};
        double y[RP_MAX_AGENTS]{};
    };

    void run_cv(const rp_observation &obs, std::vector<double> &px, std::vector<double> &py) const;
    void run_lstm(const rp_observation &obs, std::vector<double> &px, std::vector<double> &py);
    void run_external(const rp_observation &obs, std::vector<double> &px, std::vector<double> &py) const;
    void apply_noise(const rp_observation &obs, std::vector<double> &px, std::vector<double> &py);
    void shift_prediction(const RawPredSnapshot &snap, double t, std::vector<double> &px, std::vector<double> &py) const;

    rp_config cfg_{};
    static constexpr int nv_use_ = RP_PREDICTION_AGENTS;
    int np_ = 61;
    int nm_ = 50;
    double pred_dt_ = 0.05;
    double mpc_ts_ = 0.0;

    double pred_time_ = -1e30;
    bool has_p2_ = false;
    double p2_time_ = -1e30;

    std::vector<double> p2_x_; /* [np_ * nv_use_] */
    std::vector<double> p2_y_;
    std::vector<double> p2_cur_x_;
    std::vector<double> p2_cur_y_;

    std::deque<CvSample> cv_hist_;
    std::deque<RawPredSnapshot> raw_hist_;
    bool has_hold_ = false;
    RawPredSnapshot hold_snap_;

    /* LSTM 历史缓冲（40 个 50 ms 节点） */
    int lstm_hist_num_ = 0;
    std::array<std::vector<double>, RP_MAX_AGENTS> lstm_hist_x_;
    std::array<std::vector<double>, RP_MAX_AGENTS> lstm_hist_y_;

    std::mt19937 rng_;
};

} // namespace rp_core
