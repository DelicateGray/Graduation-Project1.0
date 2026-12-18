#include "reference_line.hpp"

#include <algorithm>
#include <cmath>

namespace rp_core {

namespace {
constexpr double kPi = 3.14159265358979323846;

void calc_heading_kappa(const std::vector<double> &px, const std::vector<double> &py,
                        std::vector<double> &heading, std::vector<double> &kappa) {
    const size_t n = px.size();
    heading.assign(n, 0.0);
    kappa.assign(n, 0.0);
    if (n < 2) return;

    std::vector<double> dx(n - 1), dy(n - 1);
    for (size_t i = 0; i + 1 < n; ++i) {
        dx[i] = px[i + 1] - px[i];
        dy[i] = py[i + 1] - py[i];
    }
    std::vector<double> ds(n, 1.0);
    for (size_t i = 0; i < n; ++i) {
        const double dxl = (i == 0) ? dx[0] : dx[i - 1];
        const double dxr = (i + 1 == n) ? dx.back() : dx[i];
        const double dyl = (i == 0) ? dy[0] : dy[i - 1];
        const double dyr = (i + 1 == n) ? dy.back() : dy[i];
        const double dxf = 0.5 * (dxl + dxr);
        const double dyf = 0.5 * (dyl + dyr);
        ds[i] = std::max(std::hypot(dxf, dyf), 1e-9);
        heading[i] = std::atan2(dyf, dxf);
    }
    /* unwrap 航向角，避免跨越 ±pi 导致曲率跳变 */
    for (size_t i = 1; i < n; ++i) {
        double d = heading[i] - heading[i - 1];
        while (d > kPi) { heading[i] -= 2.0 * kPi; d -= 2.0 * kPi; }
        while (d < -kPi) { heading[i] += 2.0 * kPi; d += 2.0 * kPi; }
    }
    if (n >= 3) {
        for (size_t i = 0; i < n; ++i) {
            const double dhl = (i == 0) ? (heading[1] - heading[0]) : (heading[i] - heading[i - 1]);
            const double dhr = (i + 1 == n) ? (heading[n - 1] - heading[n - 2]) : (heading[i + 1] - heading[i]);
            const double dhf = 0.5 * (dhl + dhr);
            kappa[i] = std::sin(dhf) / ds[i];
        }
    }
}
} // namespace

void ReferenceLine::init(const rp_refline &ref) {
    x_.clear();
    y_.clear();
    s_.clear();
    fai_.clear();
    kap_.clear();
    straight_x_ = false;
    straight_general_ = false;

    if (ref.n < 2) {
        /* 缺省：沿 x 轴直道 0..3000m，步长 0.1m（与 exp_selftest / TrajectoryGenerator 一致） */
        straight_x_ = true;
        straight_general_ = true;
        tx_ = 1.0;
        ty_ = 0.0;
        ds_ = 0.1;
        total_s_ = 3000.0;
        const int n = 30001;
        x_.resize(n);
        y_.assign(n, 0.0);
        s_.resize(n);
        fai_.assign(n, 0.0);
        kap_.assign(n, 0.0);
        for (int i = 0; i < n; ++i) {
            x_[i] = 0.1 * i;
            s_[i] = 0.1 * i;
        }
        return;
    }

    const int n = ref.n > RP_MAX_ND ? RP_MAX_ND : ref.n;
    x_.assign(ref.x, ref.x + n);
    y_.assign(ref.y, ref.y + n);
    s_.resize(n);
    s_[0] = 0.0;
    for (int i = 1; i < n; ++i) {
        s_[i] = s_[i - 1] + std::hypot(x_[i] - x_[i - 1], y_[i] - y_[i - 1]);
    }
    total_s_ = s_.back();
    ds_ = total_s_ / static_cast<double>(n - 1);
    calc_heading_kappa(x_, y_, fai_, kap_);

    const double line_len = std::hypot(x_.back() - x_.front(), y_.back() - y_.front());
    if (line_len > 0.0) {
        tx_ = (x_.back() - x_.front()) / line_len;
        ty_ = (y_.back() - y_.front()) / line_len;
        bool is_straight = true;
        double prev_along = 0.0;
        for (int i = 0; i < n; ++i) {
            const double dx = x_[i] - x_[0];
            const double dy = y_[i] - y_[0];
            const double along = dx * tx_ + dy * ty_;
            if (std::fabs(dy * tx_ - dx * ty_) >= 1e-8 || (i > 0 && along < prev_along)) {
                is_straight = false;
                break;
            }
            prev_along = along;
        }
        straight_general_ = is_straight;
    }
}

void ReferenceLine::xy2sd(double x, double y, double &s, double &d) const {
    if (straight_general_) {
        const double dx = x - x_[0];
        const double dy = y - y_[0];
        s = std::min(std::max(dx * tx_ + dy * ty_, 0.0), total_s_);
        d = dy * tx_ - dx * ty_;
        return;
    }

    const int n = static_cast<int>(x_.size());
    int best_k = 0;
    double best_d2 = 1e300;
    for (int i = 0; i < n; ++i) {
        const double dx = x - x_[i];
        const double dy = y - y_[i];
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
            best_d2 = d2;
            best_k = i;
        }
    }

    const int segs[2] = {std::max(best_k - 1, 0), std::min(best_k, n - 2)};
    double min_p2 = 1e300;
    for (int idx = 0; idx < 2; ++idx) {
        const int a = segs[idx];
        const double ex = x_[a + 1] - x_[a];
        const double ey = y_[a + 1] - y_[a];
        const double dx = x - x_[a];
        const double dy = y - y_[a];
        const double len = std::max(std::hypot(ex, ey), 1e-12);
        const double u = std::min(std::max((dx * ex + dy * ey) / (len * len), 0.0), 1.0);
        const double px = dx - u * ex;
        const double py = dy - u * ey;
        const double p2 = px * px + py * py;
        if (p2 < min_p2) {
            min_p2 = p2;
            s = s_[a] + u * (s_[a + 1] - s_[a]);
            d = (dy * ex - dx * ey) / len;
        }
    }
}

void ReferenceLine::xy2sd_extended(double x, double y, double &s, double &d, double &heading) const {
    if (straight_general_) {
        const double dx = x - x_.front(), dy = y - y_.front();
        s = dx * tx_ + dy * ty_;
        d = dy * tx_ - dx * ty_;
        heading = std::atan2(ty_, tx_);
        return;
    }
    xy2sd(x, y, s, d);
    double cx, cy, curvature;
    sd2xy(s, 0.0, cx, cy, heading, curvature);
    const double extension = (x - cx) * std::cos(heading) + (y - cy) * std::sin(heading);
    if (s == 0.0) s += std::min(0.0, extension);
    else if (s == total_s_) s += std::max(0.0, extension);
}

void ReferenceLine::sd2xy(double s, double d, double &x, double &y, double &fai, double &kap) const {
    if (straight_x_) {
        const double sc = std::min(std::max(s, 0.0), total_s_);
        fai = 0.0;
        kap = 0.0;
        x = sc;
        y = d;
        return;
    }
    const double sc = std::max(0.0, std::min(s, total_s_));
    const auto upper = std::upper_bound(s_.begin(), s_.end(), sc);
    const size_t b = std::max<size_t>(1, std::min<size_t>(upper - s_.begin(), s_.size() - 1));
    const size_t a = b - 1;
    const double u = (sc - s_[a]) / std::max(s_[b] - s_[a], 1e-12);
    fai = fai_[a] + u * (fai_[b] - fai_[a]);
    kap = kap_[a] + u * (kap_[b] - kap_[a]);
    x = x_[a] + u * (x_[b] - x_[a]) - d * std::sin(fai);
    y = y_[a] + u * (y_[b] - y_[a]) + d * std::cos(fai);
}

} // namespace rp_core
