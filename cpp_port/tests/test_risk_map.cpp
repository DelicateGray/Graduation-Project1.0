/* =============================================================================
 * test_risk_map.cpp — 风险场迁移的等价性/性能自检
 * -----------------------------------------------------------------------------
 * 判据直接取自 MATLAB 离线自检 exp/tests/exp_selftest.m 的 T2 组（该组当前
 * 33 PASS / 1 FAIL，T2 全部通过，可作为"黄金参考"）。这样 C++ 与 MATLAB 的
 * 对比不是"看起来差不多"，而是同一组数值断言。
 *
 * 另外加了三条 MATLAB 自检里没有的严格用例：
 *   • 直线轨迹节点上的解析值（检验线段投影与弧长累加）；
 *   • 多车叠加 = 单车结果之和（检验网格构建没有归一化污染）；
 *   • 网格外返回 NaN（检验 'none' 外插语义）。
 * ========================================================================== */
#include "risk_planner_api.h"
#include "early_risk_map.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void chk(const char *name, bool cond) {
    if (cond) {
        ++g_pass;
        std::printf("[PASS] %s\n", name);
    } else {
        ++g_fail;
        std::printf("[FAIL] %s\n", name);
    }
}

void chk_near(const char *name, double got, double want, double tol) {
    const bool ok = std::isfinite(got) && std::fabs(got - want) <= tol;
    if (!ok) std::printf("       got=%.17g want=%.17g tol=%.3g\n", got, want, tol);
    chk(name, ok);
}

/* exp_default_config() 的 prisk 段 + 50 节点/3 车道网格。 */
rp_risk_params make_prisk() {
    rp_risk_params p{};
    p.q = 5e-4;
    p.b = 0.05;
    p.c = 0.5;
    p.a_base = 0.10;
    p.sigma_min = 0.5;
    p.normalize_max = 0;
    p.grid.x_min = -10.0;
    p.grid.x_max = 120.0;
    p.grid.y_min = -10.0;
    p.grid.y_max = 10.0;
    p.grid.nx = 150;
    p.grid.ny = 60;
    return p;
}

/* 62 个节点、16 m/s 沿 x 直线：与 exp_selftest 的 PX/PY 构造一致。 */
rp_polyline straight(double x0, double v, int n, double y) {
    rp_polyline pl{};
    pl.n = n;
    for (int k = 0; k < n; ++k) {
        pl.x[k] = x0 + v * 0.05 * k;
        pl.y[k] = y;
    }
    return pl;
}

} // namespace

int main() {
    std::printf("== risk map port test ==\n");
    std::printf("%s\n", rp_build_info());

    const rp_risk_params P = make_prisk();
    {
        rp_risk_params p = P;
        p.grid = {0, 4, 1, 2, 5, 2};
        const auto path = straight(0.0, 40.0, 3, 1.0); // x = 0, 2, 4 m
        double grid[10];
        chk("early MCTS grid builds", rp_core::build_early_risk_grid(&p, &path, 1, 0, grid, nullptr, nullptr) == RP_OK);
        chk_near("early frame peak normalized", grid[0], 1.0, 1e-12);
        chk_near("early equidistant nodes select first prediction", grid[1], std::exp(-2.0), 1e-12);
        chk_near("early squared remaining prediction length", grid[2], 0.25, 1e-12);
        chk_near("early terminal prediction amplitude", grid[4], 0.0, 1e-12);
    }
    const rp_polyline ego_ahead = straight(100.0, 16.0, 62, 0.0);

    {
        rp_config cfg{};
        cfg.prisk = P;
        cfg.prisk.grid = {0, 4, 1, 2, 5, 2};
        cfg.plan.dt = 0.05;
        rp_core::ReferenceLine ref;
        ref.init(cfg.ref);
        rp_observation obs{};
        obs.ego.vx = 20.;
        obs.agents[0].length = 4.5;
        auto path = straight(0.0, 40.0, 3, 1.0);
        double legacy[10], grid[10];
        auto build = [&] {
            return rp_core::build_planning_risk_grid(cfg, obs, ref, &path, 1, grid, nullptr, nullptr);
        };
        for (int mode : {RP_PLANNER_MCTS, RP_PLANNER_DP}) {
            cfg.planner_mode = mode;
            cfg.prisk.time_tau = 0.0f;
            const auto spatial = mode == RP_PLANNER_MCTS ? rp_core::build_early_risk_grid : rp_risk_build_grid;
            for (int normalize : {0, 1}) {
                cfg.prisk.normalize_max = normalize;
                chk("zero tau reproduces each original grid byte for byte",
                    spatial(&cfg.prisk, &path, 1, obs.ego.x, legacy, nullptr, nullptr) == RP_OK &&
                    build() == RP_OK && std::memcmp(grid, legacy, sizeof(grid)) == 0);
            }
        }
        cfg.prisk.time_tau = 0.5f;
        cfg.prisk.normalize_max = 0;
        cfg.prisk.a_base = 0.;
        for (int mode : {RP_PLANNER_MCTS, RP_PLANNER_DP}) {
            cfg.planner_mode = mode;
            chk("time-weighted grid builds", build() == RP_OK);
            chk_near("common raw amplitude at time-aligned root", grid[0], 0.008, 1e-15);
            chk_near("offset between arrival and prediction times", grid[2], 0.002 * std::exp(-0.01), 1e-15);
            cfg.plan.dt = 0.1;
            build();
            chk_near("time kernel uses configured prediction step", grid[2], 0.002, 1e-15);
            cfg.plan.dt = 0.05;
        }
        cfg.prisk.a_base = P.a_base;
        obs.ego.vx = 0.5;
        build();
        chk("DP suppresses occupancy after the vehicle has passed", grid[2] < 1e-12);
        path = straight(2.0, 0.0, 3, 1.0);
        obs.ego.vx = 20.;
        build();
        chk_near("DP preserves a parked vehicle through the prediction horizon", grid[2], P.a_base, 1e-15);
        obs.ego.vx = 0.;
        build();
        chk_near("stationary ego retains finite spatial occupancy", grid[2], P.a_base, 1e-15);
        path.n = 0;
        build();
        chk("empty prediction produces no occupancy", std::all_of(grid, grid + 10, [](double v) { return v == 0.; }));
    }

    /* --- T2-1 起点幅值 = a_base + q S^2 -------------------------------- */
    const double S = 16.0 * 61 * 0.05; /* 48.8 */
    const double want0 = P.a_base + P.q * S * S;
    chk_near("T2-1 起点幅值 = a_base + q*S^2", rp_risk_eval_one(&P, &ego_ahead, 100.0, 0.0), want0,
             1e-12);

    /* --- T2-2 横向衰减 -------------------------------------------------- */
    const double r_lat = rp_risk_eval_one(&P, &ego_ahead, 100.0, 3.5);
    chk("T2-2 横向 3.5 m 衰减到 < 5%", r_lat < 0.05 * want0);

    /* --- T2-3 静止车风险为正 -------------------------------------------- */
    rp_polyline parked{};
    parked.n = 62;
    for (int k = 0; k < 62; ++k) {
        parked.x[k] = 100.0;
        parked.y[k] = 0.0;
    }
    const double r_stat = rp_risk_eval_one(&P, &parked, 100.5, 0.0);
    chk("T2-3 静止车风险 > 0.5*a_base", r_stat > 0.5 * P.a_base);
    chk_near("T2-3b 静止车解析值 = a_base*exp(-d^2/(2*sigma^2))", r_stat,
             P.a_base * std::exp(-0.25 / (2.0 * P.sigma_min * P.sigma_min)), 1e-15);

    /* --- 新增：直线节点上的解析值（严格校验投影/弧长） ------------------ */
    {
        const double s_q = 16.0 * 0.05 * 10; /* 8 m */
        const double want = P.a_base + P.q * (s_q - S) * (s_q - S);
        chk_near("EX-1 节点 k=10 处解析值", rp_risk_eval_one(&P, &ego_ahead, 100.0 + s_q, 0.0), want,
                 1e-9);
        const double s_q2 = 16.0 * 0.05 * 40; /* 32 m */
        const double want2 = P.a_base + P.q * (s_q2 - S) * (s_q2 - S);
        chk_near("EX-1b 节点 k=40 处解析值", rp_risk_eval_one(&P, &ego_ahead, 100.0 + s_q2, 0.0),
                 want2, 1e-9);
    }

    /* --- T2-4 网格尺寸与插值一致 ---------------------------------------- */
    std::vector<double> grid(static_cast<size_t>(P.grid.nx) * P.grid.ny);
    std::vector<double> xs(P.grid.nx), ys(P.grid.ny);
    rp_polyline trajs[1] = {ego_ahead};
    const rp_status st = rp_risk_build_grid(&P, trajs, 1, 100.0, grid.data(), xs.data(), ys.data());
    chk("T2-4 网格构建返回 RP_OK", st == RP_OK);
    chk_near("T2-4b x 轴起点 = ego_x - 10", xs.front(), 90.0, 1e-12);
    chk_near("T2-4c x 轴终点 = ego_x + 120", xs.back(), 220.0, 1e-12);
    chk_near("T2-4d y 轴下界 = -10", ys.front(), -10.0, 1e-12);
    chk_near("T2-4e y 轴上界 = +10", ys.back(), 10.0, 1e-12);

    const double r_direct = rp_risk_eval_one(&P, &ego_ahead, 120.0, 0.0);
    const double r_interp = rp_risk_sample_bilinear(grid.data(), P.grid.ny, P.grid.nx, xs.data(),
                                                    ys.data(), 120.0, 0.0);
    chk("T2-4f 插值 vs 直接求值 < 15%", std::isfinite(r_interp) &&
                                            std::fabs(r_interp - r_direct) < 0.15 * r_direct);
    if (!(std::isfinite(r_interp) && std::fabs(r_interp - r_direct) < 0.15 * r_direct)) {
        std::printf("       direct=%.9g interp=%.9g\n", r_direct, r_interp);
    }

    /* --- 新增：网格外 NaN ------------------------------------------------ */
    chk("EX-2 网格外返回 NaN", std::isnan(rp_risk_sample_bilinear(grid.data(), P.grid.ny, P.grid.nx,
                                                                  xs.data(), ys.data(), 89.0, 0.0)));
    chk("EX-2b 网格边界上不返回 NaN",
        std::isfinite(rp_risk_sample_bilinear(grid.data(), P.grid.ny, P.grid.nx, xs.data(),
                                              ys.data(), 90.0, -10.0)));

    /* --- 新增：多车叠加 = 单车之和 -------------------------------------- */
    {
        rp_polyline both[2] = {ego_ahead, straight(160.0, 8.0, 62, 3.5)};
        std::vector<double> g2(static_cast<size_t>(P.grid.nx) * P.grid.ny);
        rp_risk_build_grid(&P, both, 2, 100.0, g2.data(), nullptr, nullptr);
        std::vector<double> g1a(static_cast<size_t>(P.grid.nx) * P.grid.ny);
        std::vector<double> g1b(static_cast<size_t>(P.grid.nx) * P.grid.ny);
        rp_risk_build_grid(&P, &both[0], 1, 100.0, g1a.data(), nullptr, nullptr);
        rp_risk_build_grid(&P, &both[1], 1, 100.0, g1b.data(), nullptr, nullptr);
        double max_err = 0.0;
        for (size_t k = 0; k < g2.size(); ++k) {
            const double e = std::fabs(g2[k] - (g1a[k] + g1b[k]));
            if (e > max_err) max_err = e;
        }
        chk_near("EX-3 双车叠加误差", max_err, 0.0, 1e-15);
    }

    /* --- 新增：归一化到峰值 1 ------------------------------------------- */
    {
        rp_risk_params Pn = P;
        Pn.normalize_max = 1;
        std::vector<double> gn(static_cast<size_t>(Pn.grid.nx) * Pn.grid.ny);
        rp_risk_build_grid(&Pn, trajs, 1, 100.0, gn.data(), nullptr, nullptr);
        double peak = 0.0;
        for (double v : gn) peak = std::max(peak, v);
        chk_near("EX-4 normalize_max 后峰值为 1", peak, 1.0, 1e-12);
    }

    /* --- 性能：单次规划周期（150×60 网格 × 3 车） ----------------------- */
    {
        rp_polyline three[3] = {ego_ahead, straight(160.0, 8.0, 62, 3.5), straight(190.0, 12.0, 62, -3.5)};
        const int reps = 200;
        const auto t0 = std::chrono::steady_clock::now();
        for (int r = 0; r < reps; ++r) {
            rp_risk_build_grid(&P, three, 3, 100.0, grid.data(), nullptr, nullptr);
        }
        const auto t1 = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / reps;
        std::printf("[INFO] 风险网格 150x60 x 3 车：%.3f ms/次（MATLAB 版量级为数十 ms）\n", ms);
        chk("PERF-1 单次风险网格 < 20 ms", ms < 20.0);
    }

    std::printf("\n==== 结果：%d PASS / %d FAIL ====\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
