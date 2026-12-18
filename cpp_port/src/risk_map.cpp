/* =============================================================================
 * risk_map.cpp — 规划域风险场（专利式 (8)-(12)）的 C++ 实现
 * -----------------------------------------------------------------------------
 * 与 MATLAB 参考实现 exp/core/planning_risk_eval.m、planning_risk_map_patent.m
 * 逐条对齐，包括这些容易被忽略的语义：
 *   • 全零列 / 含非有限值的轨迹 = 该车无预测，整条跳过；
 *   • 线段长度 ≤ 1e-6 不参与投影，但弧长累加仍包含它（MATLAB keep 逻辑）；
 *   • 投影参数 tt 先截断到 [0,1] 再算距离，多线段取最近，s = s0 + tt*L；
 *   • 总弧长 S < 1e-6（静止目标）时退化为点核：s = 0，n = 到预测起点的距离平方；
 *   • A = a_base + q(s-S)^2，sigma = max(b*s+c, sigma_min)，多车直接叠加；
 *   • 网格行 ↔ y、列 ↔ x，与 meshgrid + griddedInterpolant({y,x},...) 一致；
 *   • 网格外返回 NaN，调用方按 0 处理（对应外插方法 'none'）。
 *
 * 性能要点：线段几何（长度、累计弧长、端点）每条预测轨迹只准备一次，
 * 网格 9000 个点复用；否则 9000×3 次调用会重复做 61 段 hypot，慢一个量级。
 * ========================================================================== */
#include "risk_planner_api.h"

#include <cmath>
#include <cstring>

namespace {

inline double clamp01(double v) { return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v); }

/* MATLAB linspace(a, b, n)，n ≥ 2。 */
inline double linstep(double a, double b, int i, int n) {
    return a + (b - a) * (static_cast<double>(i) / static_cast<double>(n - 1));
}

/* 预处理后的预测轨迹：线段端点、长度、累计弧长、总弧长。 */
struct Prepared {
    int nseg = 0;        /* 参与投影的线段数 */
    double S = 0.0;      /* 总弧长（含被过滤的微线段） */
    double x0 = 0.0, y0 = 0.0;
    bool point_like = false; /* 静止目标或没有有效线段 */
    double ax[RP_MAX_PRED], ay[RP_MAX_PRED]; /* 线段起点 */
    double ex[RP_MAX_PRED], ey[RP_MAX_PRED]; /* 线段向量 */
    double s0[RP_MAX_PRED];                  /* 线段起点累计弧长 */
    double L[RP_MAX_PRED];                   /* 线段长度 */
};

/* 返回 false 表示该轨迹不参与（无车 / 非有限 / 点数不足），与 MATLAB continue 对应。 */
bool prepare(const rp_polyline &t, Prepared &p) {
    if (t.n < 2 || t.n > RP_MAX_PRED) return false;
    bool all_zero = true;
    for (int i = 0; i < t.n; ++i) {
        const double x = t.x[i], y = t.y[i];
        if (!std::isfinite(x) || !std::isfinite(y)) return false;
        if (x != 0.0 || y != 0.0) all_zero = false;
    }
    if (all_zero) return false;

    p.nseg = 0;
    p.x0 = t.x[0];
    p.y0 = t.y[0];
    p.point_like = false;

    /* 逐段长度与累计弧长。 */
    double s0[RP_MAX_PRED];
    double seg[RP_MAX_PRED];
    s0[0] = 0.0;
    for (int k = 0; k + 1 < t.n; ++k) {
        const double dx = t.x[k + 1] - t.x[k];
        const double dy = t.y[k + 1] - t.y[k];
        seg[k] = std::sqrt(dx * dx + dy * dy);
        s0[k + 1] = s0[k] + seg[k];
    }
    p.S = s0[t.n - 1];

    if (p.S < 1e-6) {
        p.point_like = true;
        return true;
    }

    /* 过滤零长度线段（弧长仍按含微线段的值累计，与 MATLAB 一致）。 */
    int m = 0;
    for (int k = 0; k + 1 < t.n; ++k) {
        if (!(seg[k] > 1e-6)) continue;
        p.ax[m] = t.x[k];
        p.ay[m] = t.y[k];
        p.ex[m] = t.x[k + 1] - t.x[k];
        p.ey[m] = t.y[k + 1] - t.y[k];
        p.s0[m] = s0[k];
        p.L[m] = seg[k];
        ++m;
    }
    p.nseg = m;
    if (m == 0) p.point_like = true;
    return true;
}

double eval_prepared(const rp_risk_params &P, const Prepared &p, double qx, double qy) {
    double n_sq;
    double s;
    if (p.point_like) {
        const double dx = qx - p.x0;
        const double dy = qy - p.y0;
        n_sq = dx * dx + dy * dy;
        s = 0.0;
    } else {
        double best = HUGE_VAL;
        s = 0.0;
        for (int k = 0; k < p.nseg; ++k) {
            const double L = p.L[k];
            const double tt = clamp01(((qx - p.ax[k]) * p.ex[k] + (qy - p.ay[k]) * p.ey[k]) /
                                      (L * L));
            const double px = p.ax[k] + tt * p.ex[k];
            const double py = p.ay[k] + tt * p.ey[k];
            const double d2 = (qx - px) * (qx - px) + (qy - py) * (qy - py);
            if (d2 < best) {
                best = d2;
                s = p.s0[k] + tt * L;
            }
        }
        n_sq = best;
    }

    const double S = p.point_like ? 0.0 : p.S;
    const double A = P.a_base + P.q * (s - S) * (s - S);
    double sigma = P.b * s + P.c;
    if (sigma < P.sigma_min) sigma = P.sigma_min;
    return A * std::exp(-n_sq / (2.0 * sigma * sigma));
}

} // namespace

double rp_risk_eval_one(const rp_risk_params *rpp, const rp_polyline *traj, double qx, double qy) {
    if (rpp == nullptr || traj == nullptr) return 0.0;
    Prepared p;
    if (!prepare(*traj, p)) return 0.0;
    return eval_prepared(*rpp, p, qx, qy);
}

rp_status rp_risk_build_grid(const rp_risk_params *rpp, const rp_polyline *trajs, int n_traj,
                             double ego_x, double *grid, double *xs, double *ys) {
    if (rpp == nullptr || grid == nullptr || n_traj < 0) return RP_ERR_ARG;
    if (n_traj > 0 && trajs == nullptr) return RP_ERR_ARG;
    const int nx = rpp->grid.nx, ny = rpp->grid.ny;
    if (nx < 2 || ny < 2) return RP_ERR_ARG;

    Prepared prep[RP_MAX_AGENTS];
    int nprep = 0;
    const int n_use = n_traj > RP_MAX_AGENTS ? RP_MAX_AGENTS : n_traj;
    for (int k = 0; k < n_use; ++k) {
        if (prepare(trajs[k], prep[nprep])) ++nprep;
    }

    const double x0 = ego_x + rpp->grid.x_min;
    const double x1 = ego_x + rpp->grid.x_max;
    const size_t total = static_cast<size_t>(nx) * static_cast<size_t>(ny);
    std::memset(grid, 0, sizeof(double) * total);

    for (int j = 0; j < nx; ++j) {
        const double xq = linstep(x0, x1, j, nx);
        if (xs != nullptr) xs[j] = xq;
        for (int i = 0; i < ny; ++i) {
            const double yq = linstep(rpp->grid.y_min, rpp->grid.y_max, i, ny);
            if (j == 0 && ys != nullptr) ys[i] = yq;
            double acc = 0.0;
            for (int k = 0; k < nprep; ++k) acc += eval_prepared(*rpp, prep[k], xq, yq);
            grid[static_cast<size_t>(i) * nx + j] = acc;
        }
    }

    if (rpp->normalize_max) {
        double peak = 0.0;
        for (size_t k = 0; k < total; ++k) {
            if (grid[k] > peak) peak = grid[k];
        }
        if (peak > 1e-9) {
            for (size_t k = 0; k < total; ++k) grid[k] /= peak;
        }
    }
    return RP_OK;
}

double rp_risk_sample_bilinear(const double *grid, int ny, int nx, const double *xs,
                               const double *ys, double qx, double qy) {
    if (grid == nullptr || xs == nullptr || ys == nullptr || nx < 2 || ny < 2) return NAN;
    if (!(qx >= xs[0] && qx <= xs[nx - 1] && qy >= ys[0] && qy <= ys[ny - 1])) return NAN;

    int jlo = 0, jhi = nx - 1;
    while (jhi - jlo > 1) {
        const int mid = (jlo + jhi) / 2;
        if (xs[mid] <= qx) jlo = mid; else jhi = mid;
    }
    int ilo = 0, ihi = ny - 1;
    while (ihi - ilo > 1) {
        const int mid = (ilo + ihi) / 2;
        if (ys[mid] <= qy) ilo = mid; else ihi = mid;
    }

    const double tx = (qx - xs[jlo]) / (xs[jhi] - xs[jlo]);
    const double ty = (qy - ys[ilo]) / (ys[ihi] - ys[ilo]);
    const double v00 = grid[static_cast<size_t>(ilo) * nx + jlo];
    const double v01 = grid[static_cast<size_t>(ilo) * nx + jhi];
    const double v10 = grid[static_cast<size_t>(ihi) * nx + jlo];
    const double v11 = grid[static_cast<size_t>(ihi) * nx + jhi];
    return (1.0 - ty) * ((1.0 - tx) * v00 + tx * v01) + ty * ((1.0 - tx) * v10 + tx * v11);
}
