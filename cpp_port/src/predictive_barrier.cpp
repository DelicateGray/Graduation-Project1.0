#include "predictive_barrier.hpp"
#include "vehicle_geometry.hpp"
#include <algorithm>
#include <cmath>

namespace rp_core {
namespace {
using rp_geometry::Vec2;
using rp_geometry::VehicleBox;

struct ActorKnot {
    double t;
    Vec2 xy, velocity;
    double yaw;
};

double dot(Vec2 a, Vec2 b) { return a.x*b.x + a.y*b.y; }

double support(const VehicleBox &b, Vec2 n) {
    return b.half_length * std::abs(n.x*b.c + n.y*b.s)
         + b.half_width * std::abs(n.y*b.c - n.x*b.s);
}

struct Witness {
    double gap = -std::numeric_limits<double>::infinity();
    double rate = -std::numeric_limits<double>::infinity();
    Vec2 normal{};
    double actor_extent = 0.0;
    ActorKnot actor{};
};

// A positive separating-axis gap lower-bounds the Euclidean body clearance.
// Its sign stays defined during overlap, so the same test handles all actors.
Witness best_directional_plane(const VehicleBox &ego, const VehicleBox &other, const ActorKnot &knot,
                               Vec2 ego_velocity, double gamma) {
    Witness w;
    w.actor = knot;
    const Vec2 axes[] = {{ego.c,ego.s},{-ego.s,ego.c},{other.c,other.s},{-other.s,other.c}};
    const Vec2 delta{ego.x-other.x,ego.y-other.y};
    const Vec2 relative_velocity{ego_velocity.x-knot.velocity.x, ego_velocity.y-knot.velocity.y};
    for (Vec2 axis : axes) {
        const double extent = support(other, axis);
        const double projection = dot(delta, axis);
        const double gap = std::abs(projection) - support(ego, axis) - extent;
        if (w.gap >= 0.0 && gap < 0.0) continue;
        const double sign = projection >= 0.0 ? 1.0 : -1.0;
        const double separation_speed = sign * dot(relative_velocity,axis);
        const double closing = std::max(0.0,-separation_speed);
        const double h = gap-kPreviewMarginM-closing*closing/(2.0*kPreviewBrakeMps2);
        const double rate = separation_speed+gamma*h;
        // Several axes can keep two boxes apart. Keep the most feasible one
        // among geometrically separating axes, including lateral separation
        // for a faster ego passing a slow vehicle in an adjacent lane.
        if ((gap >= 0.0 && w.gap < 0.0) || rate > w.rate) {
            w.gap = gap;
            w.rate = rate;
            w.normal = {sign*axis.x,sign*axis.y};
            w.actor_extent = extent;
        }
    }
    return w;
}

using Knots = std::array<ActorKnot, RP_MAX_PRED + 1>;

int forecast(const rp_config &cfg, const rp_agent_state &a, int slot,
             const PredictionPositions &p2, bool snapshot, double age, Knots &knots) {
    knots[0] = {0.0, {a.x,a.y}, {a.vx,a.vy}, a.yaw};
    int count = 1;
    for (int j = 0; j < cfg.plan.N; ++j) {
        const double t = (j + 1) * cfg.plan.dt - (snapshot ? age : 0.0);
        const auto &prev = knots[count-1];
        if (t <= prev.t + 1e-10) continue;
        const auto offset = 2*(j*RP_PREDICTION_AGENTS + slot);
        const Vec2 end = snapshot ? Vec2{p2[offset],p2[offset+1]}
                                  : Vec2{a.x+a.vx*t,a.y+a.vy*t};
        if (!std::isfinite(end.x) || !std::isfinite(end.y)) return 0;
        const Vec2 v{(end.x-prev.xy.x)/(t-prev.t),(end.y-prev.xy.y)/(t-prev.t)};
        const double capped = std::min(t, cfg.plan.T);
        const double dt = capped-prev.t;
        const double yaw = std::hypot(v.x,v.y) > 1e-4 ? std::atan2(v.y,v.x) : prev.yaw;
        knots[count++] = {capped,{prev.xy.x+dt*v.x,prev.xy.y+dt*v.y},v,yaw};
        if (t >= cfg.plan.T) break;
    }
    return count;
}
}

rp_status fill_preview_witnesses(const rp_config &cfg, const rp_observation &obs,
                                 const PredictionPositions &p2, double p2_time,
                                 const PredictionSlotMask &valid, const double *ref_x,
                                 const double *ref_y, const double *ref_yaw, const double *ref_v,
                                 int nodes, double *params) {
    for (int k = 0; k < nodes; ++k) params[k*kPreviewNP + kFirstWitness-1] = 1.0;
    for (int i = 0; i < RP_PREDICTION_AGENTS; ++i) {
        const auto &a = obs.agents[i];
        if (!a.valid) continue;
        const double length = a.length > 0.0 ? a.length : 5.0;
        const double width = a.width > 0.0 ? a.width : 1.9;
        Knots knots;
        const int count=forecast(cfg,a,i,p2,valid[i],obs.t-p2_time,knots);
        if (count < 2) return RP_ERR_DIVERGED;
        int first = 1;
        for (int k = 0; k < nodes; ++k) {
            const double t = k*cfg.mpc.Ts;
            while (first < count-1 && knots[first].t < t) ++first;
            const auto &next = knots[first];
            const Vec2 interp{next.xy.x+(t-next.t)*next.velocity.x,
                              next.xy.y+(t-next.t)*next.velocity.y};
            const ActorKnot start = k == 0 ? knots[0] : ActorKnot{t,interp,next.velocity,next.yaw};
            // Nominal continuation only chooses the obstacle face and timestamp.
            // The solver uses its own candidate position, yaw and velocity on that face.
            const auto &e = obs.ego;
            const double yaw = k ? ref_yaw[k] : e.yaw;
            const double vx = k ? ref_v[k] : e.vx;
            const double vy = k ? 0.0 : e.vy;
            const Vec2 v{vx*std::cos(yaw)-vy*std::sin(yaw),vx*std::sin(yaw)+vy*std::cos(yaw)};
            const double x = k ? ref_x[k] : e.x;
            const double y = k ? ref_y[k] : e.y;
            VehicleBox ego(x,y,yaw,cfg.veh.length,cfg.veh.width);
            auto plane = [&](const ActorKnot &point) {
                const double tau = point.t-t;
                ego.x = x+tau*v.x;
                ego.y = y+tau*v.y;
                return best_directional_plane(ego, VehicleBox(point.xy.x,point.xy.y,point.yaw,length,width),
                                              point,v,cfg.ctl.gamma_cbf);
            };
            Witness w = plane(start);
            for (int j = first; j < count; ++j) {
                if (knots[j].t <= t+1e-10) continue;
                const Witness candidate = plane(knots[j]);
                // Retain the approach side of the first conflict. Faces chosen
                // during/after penetration can point in the opposite direction.
                if ((w.gap >= 0.0 && candidate.gap < 0.0) ||
                    (w.rate < 0.0 && candidate.rate >= 0.0)) break;
                if (candidate.rate < w.rate-1e-9) w=candidate;
            }
            double *out = params+k*kPreviewNP+kFirstWitness+kWitnessSize*i;
            out[0]=w.normal.x; out[1]=w.normal.y;
            out[2]=w.actor.xy.x; out[3]=w.actor.xy.y;
            out[4]=w.actor.velocity.x; out[5]=w.actor.velocity.y;
            out[6]=w.actor_extent; out[7]=w.actor.t-t;
            if (!std::all_of(out,out+kWitnessSize,[](double n){return std::isfinite(n);}))
                return RP_ERR_DIVERGED;
        }
    }
    return RP_OK;
}

} // namespace rp_core
