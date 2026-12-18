#pragma once
// Offline integration prototype for the frozen 50 ms planner / 25 ms MPC only.
// Caller supplies *world-frame centres in metres* and a stable track identifier.
// Do not populate obs.pred from the scenario oracle before calling this adapter.
#include "risk_planner_api.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mgs {
struct Point {double x, y;};
struct Forecast {
    std::uint64_t id;
    double t0;                    // timestamp of the last observation, never inference completion
    std::array<Point,26> xy;      // observed anchor, +0.2, ... +5.0
};
enum class Result { ok, inactive, identity, timestamp, expired, nonfinite };
inline bool finite(Point p) {return std::isfinite(p.x) && std::isfinite(p.y);}
inline Result align(rp_prediction& out, const rp_agent_state& observed, std::uint64_t track_id,
                    double now, const Forecast& f, double max_age_s) {
    static_assert(RP_MAX_PRED>=62, "external buffer size");
    out={};                       // invalid -> per-agent CV in Predictor::run_external
    if (!observed.valid) return Result::inactive;
    if (track_id!=f.id) return Result::identity;
    const double age=now-f.t0;
    if (!std::isfinite(age)||age < -1e-9||!std::isfinite(max_age_s)||max_age_s<0)
        return Result::timestamp;
    if (age>max_age_s+1e-9 || age+3.05>5.+1e-9) return Result::expired;
    if (!finite({observed.x,observed.y})) return Result::nonfinite;
    for (const auto p:f.xy) if (!finite(p)) return Result::nonfinite;
    out.n=62;
    out.dt=.05;
    out.x[0]=observed.x;
    out.y[0]=observed.y;
    for (int j=1;j<out.n;++j) {
        const double u=std::min(25.,(std::max(0.,age)+j*out.dt)/.2);
        const int k=std::min(24,static_cast<int>(u));
        const Point a=f.xy[k], b=f.xy[k+1];
        out.x[j]=a.x+(b.x-a.x)*(u-k);
        out.y[j]=a.y+(b.y-a.y)*(u-k);
        if (!finite({out.x[j],out.y[j]})) {out={}; return Result::nonfinite;}
    }
    out.valid=1;
    return Result::ok;
}
}
