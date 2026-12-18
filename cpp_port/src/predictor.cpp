#include "predictor.hpp"
#include "lstm_weights.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace rp_core {

namespace {

inline double linear_interp_extrap(const double *xg, const double *yg, int n, double xq) {
    if (n <= 0) return 0.0;
    if (n == 1) return yg[0];
    int i = 0;
    if (xq <= xg[0]) {
        i = 0;
    } else if (xq >= xg[n - 1]) {
        i = n - 2;
    } else {
        auto it = std::upper_bound(xg, xg + n, xq);
        i = static_cast<int>(it - xg) - 1;
        i = std::min(std::max(i, 0), n - 2);
    }
    const double dx = xg[i + 1] - xg[i];
    if (std::fabs(dx) < 1e-12) return yg[i];
    return yg[i] + (xq - xg[i]) / dx * (yg[i + 1] - yg[i]);
}

inline double sigmoid(double x) { return 1.0 / (1.0 + std::exp(-x)); }

void linear_forward(const double *W, const double *b, int out_dim, int in_dim,
                    const double *x, double *y) {
    for (int r = 0; r < out_dim; ++r) {
        double acc = b[r];
        const double *Wr = W + r * in_dim;
        for (int c = 0; c < in_dim; ++c) {
            acc += Wr[c] * x[c];
        }
        y[r] = acc;
    }
}

void lstm_cell_forward(const double *W_hh, const double *W_ih,
                       const double *b_hh, const double *b_ih,
                       int H, int I, const double *x,
                       double *h, double *c) {
    /* PyTorch/MATLAB 门控顺序：i(0), f(1), g(2), o(3) */
    double h_next[64]{};
    double c_next[64]{};
    for (int j = 0; j < H; ++j) {
        auto gate = [&](int g) {
            const int row = g * H + j;
            double v = b_hh[row] + b_ih[row];
            const double *wh = W_hh + row * H;
            const double *wi = W_ih + row * I;
            for (int k = 0; k < H; ++k) v += wh[k] * h[k];
            for (int k = 0; k < I; ++k) v += wi[k] * x[k];
            return v;
        };
        const double ig = sigmoid(gate(0));
        const double fg = sigmoid(gate(1));
        const double cg = std::tanh(gate(2));
        const double og = sigmoid(gate(3));
        c_next[j] = fg * c[j] + ig * cg;
        h_next[j] = og * std::tanh(c_next[j]);
    }
    std::memcpy(h, h_next, sizeof(double) * static_cast<size_t>(H));
    std::memcpy(c, c_next, sizeof(double) * static_cast<size_t>(H));
}

void lstm_predict_single(const double orig_x[20], const double orig_y[20],
                         double out_x[30], double out_y[30]) {
    using namespace rp_lstm_weights;
    constexpr int kHist = 20;
    constexpr int kPred = 30;
    constexpr int kEmb = 32;
    constexpr int kHid = 32;

    const double off_x = orig_x[0];
    const double off_y = orig_y[0];
    double tx[kHist], ty[kHist];
    for (int i = 0; i < kHist; ++i) {
        tx[i] = orig_x[i] - off_x;
        ty[i] = orig_y[i] - off_y;
    }

    /* 旋转至末点对准 +X 轴（等价于 data_preprocess.m） */
    const double theta = -std::atan2(ty[kHist - 1], tx[kHist - 1]);
    const double cs = std::cos(theta);
    const double sn = std::sin(theta);
    double rx[kHist], ry[kHist];
    for (int i = 0; i < kHist; ++i) {
        rx[i] = cs * tx[i] - sn * ty[i];
        ry[i] = sn * tx[i] + cs * ty[i];
    }

    const double ref_x = rx[0], ref_y = ry[0];
    double rel_x[kHist], rel_y[kHist];
    rel_x[0] = 0.0;
    rel_y[0] = 0.0;
    for (int i = 1; i < kHist; ++i) {
        rel_x[i] = rx[i] - rx[i - 1];
        rel_y[i] = ry[i] - ry[i - 1];
    }

    /* Encoder */
    double h[kHid]{}, c[kHid]{};
    double emb[kEmb];
    for (int i = 0; i < kHist; ++i) {
        const double in2[2] = {rel_x[i], rel_y[i]};
        linear_forward(ENC_MODULE_LINEAR1_WEIGHT, ENC_MODULE_LINEAR1_BIAS, kEmb, 2, in2, emb);
        for (int j = 0; j < kEmb; ++j) emb[j] = std::max(0.0, emb[j]);
        lstm_cell_forward(ENC_MODULE_LSTM1_WEIGHT_HH, ENC_MODULE_LSTM1_WEIGHT_IH,
                          ENC_MODULE_LSTM1_BIAS_HH, ENC_MODULE_LSTM1_BIAS_IH,
                          kHid, kEmb, emb, h, c);
    }

    /* Decoder */
    double dec_in[2] = {rel_x[kHist - 1], rel_y[kHist - 1]};
    double pred_rel_x[kPred], pred_rel_y[kPred];
    for (int i = 0; i < kPred; ++i) {
        linear_forward(DEC_MODULE_LINEAR1_WEIGHT, DEC_MODULE_LINEAR1_BIAS, kEmb, 2, dec_in, emb);
        for (int j = 0; j < kEmb; ++j) emb[j] = std::max(0.0, emb[j]);
        lstm_cell_forward(DEC_MODULE_LSTM1_WEIGHT_HH, DEC_MODULE_LSTM1_WEIGHT_IH,
                          DEC_MODULE_LSTM1_BIAS_HH, DEC_MODULE_LSTM1_BIAS_IH,
                          kHid, kEmb, emb, h, c);
        double out2[2];
        linear_forward(DEC_MODULE_LINEAR2_WEIGHT, DEC_MODULE_LINEAR2_BIAS, 2, kHid, h, out2);
        pred_rel_x[i] = out2[0];
        pred_rel_y[i] = out2[1];
        dec_in[0] = out2[0];
        dec_in[1] = out2[1];
    }

    /* 还原绝对坐标（data_postprocess.m） */
    double ax = ref_x, ay = ref_y;
    for (int i = 1; i < kHist; ++i) {
        ax += rel_x[i];
        ay += rel_y[i];
    }
    const double cs_inv = cs;
    const double sn_inv = -sn;
    for (int i = 0; i < kPred; ++i) {
        ax += pred_rel_x[i];
        ay += pred_rel_y[i];
        out_x[i] = cs_inv * ax - sn_inv * ay + off_x;
        out_y[i] = sn_inv * ax + cs_inv * ay + off_y;
    }
}

} // namespace

void Predictor::init(const rp_config &cfg) {
    cfg_ = cfg;
    np_ = std::min(std::max(cfg.plan.N, 2), RP_MAX_PRED);
    nm_ = std::min(std::max(cfg.mpc.N, 1), RP_MAX_HORIZON - 1);
    pred_dt_ = cfg.plan.dt > 0.0 ? cfg.plan.dt : 0.05;
    mpc_ts_ = cfg.mpc.Ts;
    reset();
}

void Predictor::reset() {
    pred_time_ = -1e30;
    has_p2_ = false;
    p2_time_ = -1e30;
    p2_x_.assign(static_cast<size_t>(np_ * nv_use_), 0.0);
    p2_y_.assign(static_cast<size_t>(np_ * nv_use_), 0.0);
    p2_cur_x_.assign(static_cast<size_t>(nv_use_), 0.0);
    p2_cur_y_.assign(static_cast<size_t>(nv_use_), 0.0);
    cv_hist_.clear();
    raw_hist_.clear();
    has_hold_ = false;
    lstm_hist_num_ = 0;
    for (auto &v : lstm_hist_x_) v.clear();
    for (auto &v : lstm_hist_y_) v.clear();
    rng_.seed(1000u + cfg_.seed);
}

void Predictor::step(const rp_observation &obs,
                     std::array<double, RP_MAX_HORIZON * RP_MAX_AGENTS * 2> &p1_out,
                     std::array<double, RP_MAX_PRED * RP_MAX_AGENTS * 2> &p2_out,
                     std::array<double, RP_MAX_AGENTS * 2> &p2_cur_out,
                     double &p2_time_out,
                     bool &refreshed_out) {
    const double t = obs.t;
    const bool same_step = std::fabs(t - pred_time_) < 1e-9;
    pred_time_ = t;

    const auto prediction_tick = [&](double time) { return std::floor(time / pred_dt_ + 1e-9); };

    /* 更新 CV 历史 */
    CvSample smp;
    smp.t = t;
    for (int i = 0; i < nv_use_; ++i) {
        smp.x[i] = obs.agents[i].valid ? obs.agents[i].x : 0.0;
        smp.y[i] = obs.agents[i].valid ? obs.agents[i].y : 0.0;
    }
    if (same_step && !cv_hist_.empty()) {
        cv_hist_.back() = smp;
    } else {
        cv_hist_.push_back(smp);
    }
    while (!cv_hist_.empty() && cv_hist_.front().t < t - 0.5) {
        cv_hist_.pop_front();
    }

    refreshed_out = false;
    if (!has_p2_ || prediction_tick(t) != prediction_tick(p2_time_)) {
        refreshed_out = true;
        std::vector<double> px(static_cast<size_t>(np_ * nv_use_), 0.0);
        std::vector<double> py(static_cast<size_t>(np_ * nv_use_), 0.0);

        const bool hold_mode = (cfg_.noise.type == RP_NOISE_HOLD);
        if (hold_mode && has_hold_ && (t - hold_snap_.t) < cfg_.noise.hold - 1e-9) {
            shift_prediction(hold_snap_, t, px, py);
        } else {
            if (cfg_.prediction_mode == RP_PRED_EXTERNAL) {
                run_external(obs, px, py);
            } else if (cfg_.prediction_mode == RP_PRED_LSTM) {
                run_lstm(obs, px, py);
            } else {
                run_cv(obs, px, py);
            }

            if (hold_mode) {
                has_hold_ = true;
                hold_snap_.t = t;
                hold_snap_.px = px;
                hold_snap_.py = py;
                hold_snap_.cur_x.resize(nv_use_);
                hold_snap_.cur_y.resize(nv_use_);
                for (int i = 0; i < nv_use_; ++i) {
                    hold_snap_.cur_x[i] = obs.agents[i].valid ? obs.agents[i].x : 0.0;
                    hold_snap_.cur_y[i] = obs.agents[i].valid ? obs.agents[i].y : 0.0;
                }
            } else {
                apply_noise(obs, px, py);
            }
        }

        for (int i = 0; i < nv_use_; ++i) {
            if (!obs.agents[i].valid) {
                for (int j = 0; j < np_; ++j) {
                    px[static_cast<size_t>(j * nv_use_ + i)] = 0.0;
                    py[static_cast<size_t>(j * nv_use_ + i)] = 0.0;
                }
            }
            p2_cur_x_[i] = obs.agents[i].valid ? obs.agents[i].x : 0.0;
            p2_cur_y_[i] = obs.agents[i].valid ? obs.agents[i].y : 0.0;
        }
        p2_x_ = std::move(px);
        p2_y_ = std::move(py);
        p2_time_ = t;
        has_p2_ = true;
    }

    /* 控制域时间对齐（按节点绝对时刻在 [c0; P2] 上线性插值，首点锁实测） */
    p1_out.fill(0.0);
    p2_out.fill(0.0);
    p2_cur_out.fill(0.0);

    std::vector<double> tg(static_cast<size_t>(np_ + 1));
    tg[0] = 0.0;
    for (int j = 0; j < np_; ++j) tg[j + 1] = pred_dt_ * static_cast<double>(j + 1);

    std::vector<double> vx_buf(static_cast<size_t>(np_ + 1));
    std::vector<double> vy_buf(static_cast<size_t>(np_ + 1));
    const double t_off = t - p2_time_;

    for (int i = 0; i < nv_use_; ++i) {
        p2_cur_out[2 * i] = p2_cur_x_[i];
        p2_cur_out[2 * i + 1] = p2_cur_y_[i];

        for (int j = 0; j < np_; ++j) {
            const double pxv = p2_x_[static_cast<size_t>(j * nv_use_ + i)];
            const double pyv = p2_y_[static_cast<size_t>(j * nv_use_ + i)];
            p2_out[static_cast<size_t>(j * nv_use_ * 2 + 2 * i)] = pxv;
            p2_out[static_cast<size_t>(j * nv_use_ * 2 + 2 * i + 1)] = pyv;
        }

        if (!obs.agents[i].valid) continue;

        vx_buf[0] = p2_cur_x_[i];
        vy_buf[0] = p2_cur_y_[i];
        for (int j = 0; j < np_; ++j) {
            vx_buf[j + 1] = p2_x_[static_cast<size_t>(j * nv_use_ + i)];
            vy_buf[j + 1] = p2_y_[static_cast<size_t>(j * nv_use_ + i)];
        }

        for (int m = 0; m <= nm_; ++m) {
            const double tq = t_off + static_cast<double>(m) * mpc_ts_;
            double x_interp = linear_interp_extrap(tg.data(), vx_buf.data(), np_ + 1, tq);
            double y_interp = linear_interp_extrap(tg.data(), vy_buf.data(), np_ + 1, tq);
            if (m == 0) {
                x_interp = obs.agents[i].x;
                y_interp = obs.agents[i].y;
            }
            p1_out[static_cast<size_t>(m * nv_use_ * 2 + 2 * i)] = x_interp;
            p1_out[static_cast<size_t>(m * nv_use_ * 2 + 2 * i + 1)] = y_interp;
        }
    }
    p2_time_out = p2_time_;
}

void Predictor::run_cv(const rp_observation &obs, std::vector<double> &px, std::vector<double> &py) const {
    const double t = obs.t;
    int old_idx = -1;
    for (int idx = static_cast<int>(cv_hist_.size()) - 1; idx >= 0; --idx) {
        if (cv_hist_[idx].t <= t - 0.2 + 1e-9) {
            old_idx = idx;
            break;
        }
    }
    for (int i = 0; i < nv_use_; ++i) {
        if (!obs.agents[i].valid) continue;
        double vx = obs.agents[i].vx;
        double vy = obs.agents[i].vy;
        if (old_idx >= 0) {
            const double dtt = t - cv_hist_[old_idx].t;
            if (dtt > 1e-6) {
                vx = (obs.agents[i].x - cv_hist_[old_idx].x[i]) / dtt;
                vy = (obs.agents[i].y - cv_hist_[old_idx].y[i]) / dtt;
            }
        }
        for (int j = 0; j < np_; ++j) {
            const double tau = pred_dt_ * static_cast<double>(j + 1);
            px[static_cast<size_t>(j * nv_use_ + i)] = obs.agents[i].x + vx * tau;
            py[static_cast<size_t>(j * nv_use_ + i)] = obs.agents[i].y + vy * tau;
        }
    }
}

void Predictor::run_external(const rp_observation &obs, std::vector<double> &px, std::vector<double> &py) const {
    for (int i = 0; i < nv_use_; ++i) {
        if (!obs.agents[i].valid) continue;
        const rp_prediction &pr = obs.pred[i];
        if (!pr.valid || pr.n < 2 || pr.dt <= 0.0) {
            /* 外部未提供有效预测时回退至匀速外推 */
            for (int j = 0; j < np_; ++j) {
                const double tau = pred_dt_ * static_cast<double>(j + 1);
                px[static_cast<size_t>(j * nv_use_ + i)] = obs.agents[i].x + obs.agents[i].vx * tau;
                py[static_cast<size_t>(j * nv_use_ + i)] = obs.agents[i].y + obs.agents[i].vy * tau;
            }
            continue;
        }

        /* 判断节点 0 是否与当前时刻一致（oracle 传入 62 点时节点 0 = 当前） */
        std::vector<double> tg(static_cast<size_t>(pr.n));
        const bool node0_is_now =
            (pr.n >= np_ + 1) ||
            (std::hypot(pr.x[0] - obs.agents[i].x, pr.y[0] - obs.agents[i].y) < 1e-3);
        const double t0 = node0_is_now ? 0.0 : pr.dt;
        for (int k = 0; k < pr.n; ++k) tg[k] = t0 + static_cast<double>(k) * pr.dt;

        for (int j = 0; j < np_; ++j) {
            const double tau = pred_dt_ * static_cast<double>(j + 1);
            px[static_cast<size_t>(j * nv_use_ + i)] = linear_interp_extrap(tg.data(), pr.x, pr.n, tau);
            py[static_cast<size_t>(j * nv_use_ + i)] = linear_interp_extrap(tg.data(), pr.y, pr.n, tau);
        }
    }
}

void Predictor::run_lstm(const rp_observation &obs, std::vector<double> &px, std::vector<double> &py) {
    constexpr int kMaxHist = 40;
    if (lstm_hist_num_ == 0) {
        for (int i = 0; i < nv_use_; ++i) {
            lstm_hist_x_[i].assign(1, obs.agents[i].valid ? obs.agents[i].x : 0.0);
            lstm_hist_y_[i].assign(1, obs.agents[i].valid ? obs.agents[i].y : 0.0);
        }
        lstm_hist_num_ = 1;
    } else if (lstm_hist_num_ < kMaxHist) {
        for (int i = 0; i < nv_use_; ++i) {
            lstm_hist_x_[i].push_back(obs.agents[i].valid ? obs.agents[i].x : 0.0);
            lstm_hist_y_[i].push_back(obs.agents[i].valid ? obs.agents[i].y : 0.0);
        }
        ++lstm_hist_num_;
    } else {
        for (int i = 0; i < nv_use_; ++i) {
            std::rotate(lstm_hist_x_[i].begin(), lstm_hist_x_[i].begin() + 1, lstm_hist_x_[i].end());
            std::rotate(lstm_hist_y_[i].begin(), lstm_hist_y_[i].begin() + 1, lstm_hist_y_[i].end());
            lstm_hist_x_[i].back() = obs.agents[i].valid ? obs.agents[i].x : 0.0;
            lstm_hist_y_[i].back() = obs.agents[i].valid ? obs.agents[i].y : 0.0;
        }
    }

    if (lstm_hist_num_ < kMaxHist) {
        run_cv(obs, px, py);
        return;
    }

    /* 40 点 50ms -> 20 点 100ms（取偶数索引 1,3,...,39 对应 MATLAB 2*j），推理 30 点再插值到 50ms */
    double t100[31], t50[62];
    for (int i = 0; i < 31; ++i) t100[i] = 1.0 + 2.0 * i;
    for (int i = 0; i < 62; ++i) t50[i] = 1.0 + i;

    for (int i = 0; i < nv_use_; ++i) {
        if (!obs.agents[i].valid) continue;
        double h100_x[20], h100_y[20];
        for (int j = 0; j < 20; ++j) {
            h100_x[j] = lstm_hist_x_[i][static_cast<size_t>(2 * j + 1)];
            h100_y[j] = lstm_hist_y_[i][static_cast<size_t>(2 * j + 1)];
        }
        double p100_x[30], p100_y[30];
        lstm_predict_single(h100_x, h100_y, p100_x, p100_y);

        double interp_x[31], interp_y[31];
        interp_x[0] = h100_x[19];
        interp_y[0] = h100_y[19];
        for (int k = 0; k < 30; ++k) {
            interp_x[k + 1] = p100_x[k];
            interp_y[k + 1] = p100_y[k];
        }
        for (int j = 0; j < np_; ++j) {
            const double tq = t50[j + 1];
            px[static_cast<size_t>(j * nv_use_ + i)] = linear_interp_extrap(t100, interp_x, 31, tq);
            py[static_cast<size_t>(j * nv_use_ + i)] = linear_interp_extrap(t100, interp_y, 31, tq);
        }
    }
}

void Predictor::apply_noise(const rp_observation &obs, std::vector<double> &px, std::vector<double> &py) {
    std::normal_distribution<double> norm01(0.0, 1.0);
    // Keep the original random stream for legacy scenarios with at most three actors.
    int noise_slots = 3;
    for (int i = 3; i < nv_use_; ++i) {
        if (obs.agents[i].valid) noise_slots = i + 1;
    }
    switch (cfg_.noise.type) {
    case RP_NOISE_NONE:
        return;
    case RP_NOISE_IID:
        for (int j = 0; j < np_; ++j) {
            for (int i = 0; i < noise_slots; ++i) {
                const size_t k = static_cast<size_t>(j * nv_use_ + i);
                px[k] += cfg_.noise.pos_std * norm01(rng_);
                py[k] += cfg_.noise.pos_std * norm01(rng_);
            }
        }
        return;
    case RP_NOISE_DRIFT: {
        std::vector<double> evx(nv_use_), evy(nv_use_);
        for (int i = 0; i < noise_slots; ++i) {
            evx[i] = cfg_.noise.vel_std * norm01(rng_);
            evy[i] = cfg_.noise.vel_std * norm01(rng_);
        }
        for (int j = 0; j < np_; ++j) {
            const double tau = pred_dt_ * static_cast<double>(j + 1);
            for (int i = 0; i < nv_use_; ++i) {
                px[static_cast<size_t>(j * nv_use_ + i)] += tau * evx[i];
                py[static_cast<size_t>(j * nv_use_ + i)] += tau * evy[i];
            }
        }
        return;
    }
    case RP_NOISE_DELAY: {
        RawPredSnapshot snap;
        snap.t = obs.t;
        snap.px = px;
        snap.py = py;
        snap.cur_x.resize(nv_use_);
        snap.cur_y.resize(nv_use_);
        for (int i = 0; i < nv_use_; ++i) {
            snap.cur_x[i] = obs.agents[i].valid ? obs.agents[i].x : 0.0;
            snap.cur_y[i] = obs.agents[i].valid ? obs.agents[i].y : 0.0;
        }
        raw_hist_.push_back(snap);
        while (!raw_hist_.empty() && raw_hist_.front().t < obs.t - cfg_.noise.delay - 0.2) {
            raw_hist_.pop_front();
        }
        int best = -1;
        for (int idx = static_cast<int>(raw_hist_.size()) - 1; idx >= 0; --idx) {
            if (raw_hist_[idx].t <= obs.t - cfg_.noise.delay + 1e-9) {
                best = idx;
                break;
            }
        }
        if (best >= 0) {
            shift_prediction(raw_hist_[best], obs.t, px, py);
        }
        return;
    }
    default:
        return;
    }
}

void Predictor::shift_prediction(const RawPredSnapshot &snap, double t,
                                 std::vector<double> &px, std::vector<double> &py) const {
    std::vector<double> tg(static_cast<size_t>(np_ + 1));
    tg[0] = 0.0;
    for (int j = 0; j < np_; ++j) tg[j + 1] = pred_dt_ * static_cast<double>(j + 1);

    std::vector<double> vx_buf(static_cast<size_t>(np_ + 1));
    std::vector<double> vy_buf(static_cast<size_t>(np_ + 1));
    const double dt_shift = t - snap.t;

    for (int i = 0; i < nv_use_; ++i) {
        vx_buf[0] = snap.cur_x[i];
        vy_buf[0] = snap.cur_y[i];
        for (int j = 0; j < np_; ++j) {
            vx_buf[j + 1] = snap.px[static_cast<size_t>(j * nv_use_ + i)];
            vy_buf[j + 1] = snap.py[static_cast<size_t>(j * nv_use_ + i)];
        }
        for (int j = 0; j < np_; ++j) {
            const double tq = pred_dt_ * static_cast<double>(j + 1) + dt_shift;
            px[static_cast<size_t>(j * nv_use_ + i)] = linear_interp_extrap(tg.data(), vx_buf.data(), np_ + 1, tq);
            py[static_cast<size_t>(j * nv_use_ + i)] = linear_interp_extrap(tg.data(), vy_buf.data(), np_ + 1, tq);
        }
    }
}

} // namespace rp_core
