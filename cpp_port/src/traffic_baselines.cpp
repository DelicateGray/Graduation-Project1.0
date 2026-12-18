#include "traffic_baselines.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rp_core {
namespace {
template <class T> T bounded(T value, T lower, T upper) {
    return std::max(lower,std::min(upper,value));
}
struct Vehicle {
    double s, d, speed, length;
};
struct Neighbours {
    const Vehicle *ahead = nullptr;
    const Vehicle *behind = nullptr;
};

Neighbours neighbours(const std::vector<Vehicle> &traffic, double s, double lane_d, double width) {
    Neighbours n;
    for (const auto &v : traffic) {
        if (std::abs(v.d - lane_d) > width * 0.5) continue;
        if (v.s >= s && (!n.ahead || v.s < n.ahead->s)) n.ahead = &v;
        if (v.s < s && (!n.behind || v.s > n.behind->s)) n.behind = &v;
    }
    return n;
}

// Treiber IDM parameters: a=1.5 m/s2, b=2 m/s2, T=1.5 s, s0=2 m, exponent 4.
double idm(const Vehicle &car, const Vehicle *leader, double desired) {
    constexpr double a = 1.5, b = 2.0;
    double penalty = 0.0;
    if (leader) {
        const double gap = std::max(0.1, leader->s - car.s - (car.length + leader->length) * 0.5);
        const double wanted = 2 + std::max(0.0, car.speed * 1.5 +
                                car.speed * (car.speed - leader->speed) / (2 * std::sqrt(a * b)));
        penalty = std::pow(wanted / gap, 2);
    }
    return a * (1 - std::pow(car.speed / std::max(1.0, desired), 4) - penalty);
}

double follower_change(const Vehicle *follower, const Vehicle *before,
                       const Vehicle *after, double desired) {
    if (!follower) return 0;
    return idm(*follower, after, desired) - idm(*follower, before, desired);
}

// Quintic lateral curve with measured initial rate, zero endpoint rates/accelerations.
double lateral(double d, double rate, double target, double t, double duration) {
    const double u = bounded(t / duration, 0.0, 1.0);
    const double u2 = u*u, u3 = u2*u, u4 = u3*u, u5 = u4*u;
    return d + (target-d)*(10*u3-15*u4+6*u5) + rate*duration*(u-6*u3+8*u4-3*u5);
}

void set_point(const ReferenceLine &ref, rp_plan_output &out, int k, double s, double d,
               double initial_yaw, double speed, double dt) {
    auto &p = out.plan[k];
    double heading, curvature;
    ref.sd2xy(s, d, p.x, p.y, heading, curvature);
    p.yaw = initial_yaw;
    p.v = speed;
    if (k) {
        const auto &prev = out.plan[k-1];
        const double dx = p.x-prev.x, dy = p.y-prev.y;
        p.yaw = std::hypot(dx,dy) > 1e-7 ? std::atan2(dy,dx) : prev.yaw;
        p.v = std::hypot(dx,dy)/dt;
    }
}

double longitudinal_offset(double x, double y, double ox, double oy, double heading) {
    return (x-ox)*std::cos(heading) + (y-oy)*std::sin(heading);
}

std::vector<Vehicle> traffic_at(const rp_observation &obs, const std::vector<rp_polyline> &pred,
                                const ReferenceLine &ref, int k, double s0, double heading, double dt) {
    std::vector<Vehicle> traffic;
    for (size_t i=0; i<pred.size(); ++i) {
        if (!obs.agents[i].valid || k >= pred[i].n) continue;
        const auto &line = pred[i];
        double projection, d;
        ref.xy2sd(line.x[k], line.y[k], projection, d);
        // Signed tangent distance also preserves the order of cars upstream of a finite reference line.
        const double s = s0 + longitudinal_offset(line.x[k],line.y[k],obs.ego.x,obs.ego.y,heading);
        const int j = std::max(0,k-1);
        const double v = k ? std::hypot(line.x[k]-line.x[j],line.y[k]-line.y[j])/dt :
                                std::hypot(obs.agents[i].vx,obs.agents[i].vy);
        traffic.push_back({s,d,v,obs.agents[i].length});
    }
    return traffic;
}

bool intersects(const rp_traj_point &p, double el, double ew, const rp_agent_state &a,
                const rp_polyline &line, int k) {
    const int j=std::max(0,k-1);
    double yaw=a.yaw;
    const double dx=line.x[k]-line.x[j], dy=line.y[k]-line.y[j];
    if (std::hypot(dx,dy)>1e-6) yaw=std::atan2(dy,dx);
    constexpr double halfpi=1.5707963267948966;
    for (double axis : {p.yaw,p.yaw+halfpi,yaw,yaw+halfpi}) {
        const double span=(el*std::abs(std::cos(p.yaw-axis))+ew*std::abs(std::sin(p.yaw-axis))+
             a.length*std::abs(std::cos(yaw-axis))+a.width*std::abs(std::sin(yaw-axis)))*0.5;
        if (std::abs(longitudinal_offset(p.x,p.y,line.x[k],line.y[k],axis))>span) return false;
    }
    return true;
}

bool on_road(const rp_traj_point &p, const rp_config &cfg) {
    const double half_span=(std::abs(std::cos(p.yaw))*cfg.veh.width+
                            std::abs(std::sin(p.yaw))*cfg.veh.length)*0.5;
    return std::abs(p.y)+half_span <= cfg.road_half_w;
}
} // namespace

bool plan_traffic_baseline(const rp_config &cfg, const ReferenceLine &ref,
                           const rp_observation &obs, const std::vector<rp_polyline> &pred,
                           int &target_lane, bool &changing, rp_plan_output &out, int &nodes) {
    const int n=std::min(cfg.plan.N, RP_MAX_HORIZON);
    const double dt=cfg.plan.dt, T=(n-1)*dt, width=cfg.lane_width;
    double s0,d0,rx,ry,heading,curvature;
    ref.xy2sd(obs.ego.x,obs.ego.y,s0,d0);
    ref.sd2xy(s0,0,rx,ry,heading,curvature);
    const double rel=obs.ego.yaw-heading;
    const double v0=std::max(0.0,obs.ego.vx*std::cos(rel)-obs.ego.vy*std::sin(rel));
    const double d_rate=obs.ego.vx*std::sin(rel)+obs.ego.vy*std::cos(rel);
    const int lane=bounded(int(std::lround(d0/width)),-1,1);
    nodes=0;
    if (cfg.planner_mode==RP_PLANNER_IDM_MOBIL) {
        const auto traffic=traffic_at(obs,pred,ref,0,s0,heading,dt);
        const Vehicle ego{s0,d0,v0,cfg.veh.length};
        const auto old=neighbours(traffic,s0,lane*width,width);
        if (changing && std::abs(d0-target_lane*width)<0.25) changing=false;
        if (!changing) {
            target_lane=lane;
            double best=0.2;  // MOBIL incentive threshold in m/s2.
            for (int cand : {lane-1,lane+1}) {
                if (cand < -1 || cand>1) continue;
                ++nodes;
                rp_traj_point endpoint{};
                ref.sd2xy(s0+v0*T,cand*width,endpoint.x,endpoint.y,endpoint.yaw,curvature);
                if (!on_road(endpoint,cfg)) continue;
                const auto next=neighbours(traffic,s0,cand*width,width);
                if (next.behind && idm(*next.behind,&ego,cfg.v_des)<-4.0) continue;
                const double gain=idm(ego,next.ahead,cfg.v_des)-idm(ego,old.ahead,cfg.v_des)
                    +0.3*(follower_change(next.behind,next.ahead,&ego,cfg.v_des)
                         +follower_change(old.behind,&ego,old.ahead,cfg.v_des));
                if (gain>best) { best=gain; target_lane=cand; }
            }
            changing=target_lane!=lane;
        }
        out.n=n;
        double s=s0, v=v0;
        for (int k=0;k<n;++k) {
            const double d=lateral(d0,d_rate,target_lane*width,k*dt,T);
            set_point(ref,out,k,s,d,obs.ego.yaw,v,dt);
            const auto frame=traffic_at(obs,pred,ref,k,s0,heading,dt);
            const auto leader=neighbours(frame,s,target_lane*width,width);
            const Vehicle at{s,d,v,cfg.veh.length};
            double a=idm(at,leader.ahead,cfg.v_des);
            if (std::abs(d-lane*width)<width*0.5)
                a=std::min(a,idm(at,neighbours(frame,s,lane*width,width).ahead,cfg.v_des));
            const double vn=std::max(0.0,v+bounded(a,cfg.mcts.a_min,cfg.mcts.a_max)*dt);
            s+=(v+vn)*0.5*dt;
            v=vn;
        }
        return true;
    }

    // Werling-style velocity keeping. Quartic longitudinal and quintic lateral polynomials
    // share the same 3 s prediction window and tracking MPC as the other benchmark planners.
    double best=std::numeric_limits<double>::infinity();
    for (int cand=-1; cand<=1; ++cand) {
        if (std::abs(cand-lane)>1) continue;
        for (double duration : {2.5,T}) for (double dv : {-6.0,-3.0,0.0,3.0}) {
            ++nodes;
            const double target_v=bounded(cfg.v_des+dv,0.0,cfg.mcts.v_max);
            const double delta=target_v-v0;
            const double peak_accel=1.5*delta/T;
            if (peak_accel<cfg.mcts.a_min || peak_accel>cfg.mcts.a_max) continue;
            rp_plan_output candidate{};
            candidate.n=n;
            bool valid=true;
            double cost=0.0, prev_d[3]={d0,d0,d0};
            for (int k=0; k<n && valid; ++k) {
                const double t=k*dt, u=t/T;
                const double s=s0+v0*t+delta*T*(u*u*u-0.5*u*u*u*u);
                const double d=lateral(d0,d_rate,cand*width,t,duration);
                set_point(ref,candidate,k,s,d,obs.ego.yaw,v0,dt);
                const auto &p=candidate.plan[k];
                valid=on_road(p,cfg);
                for (size_t i=0; i<pred.size() && valid; ++i)
                    if (obs.agents[i].valid && k<pred[i].n)
                        valid=!intersects(p,cfg.veh.length,cfg.veh.width,obs.agents[i],pred[i],k);
                const double long_jerk=delta*(6-12*u)/(T*T);
                const double lat_jerk=k<3 ? 0 : (d-3*prev_d[0]+3*prev_d[1]-prev_d[2])/(dt*dt*dt);
                cost+=dt*(0.02*(long_jerk*long_jerk+lat_jerk*lat_jerk)+0.05*d*d);
                prev_d[2]=prev_d[1]; prev_d[1]=prev_d[0]; prev_d[0]=d;
            }
            cost+=0.5*(target_v-cfg.v_des)*(target_v-cfg.v_des)+0.15*std::abs(cand-lane);
            if (valid && cost<best) { best=cost; out=candidate; }
        }
    }
    return std::isfinite(best);
}
} // namespace rp_core
