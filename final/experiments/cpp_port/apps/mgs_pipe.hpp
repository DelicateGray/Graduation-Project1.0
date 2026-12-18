#pragma once

#include "mgs_packet.hpp"
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

namespace mgs {

inline bool pipe_enabled() {
    static const char *value = std::getenv("RP_MGS_PIPE");
    return value && !std::strcmp(value, "1");
}

// One process per case. This fixed-slot scenario engine never reassigns a slot.
// Only a valid packet for the current observation is accepted. No lookahead.
class Pipe {
    static constexpr int S = RP_PREDICTION_AGENTS;
    static_assert(S == 5, "MGS protocol v1 has 5 slots");
    std::ofstream steps_, readback_;
    std::array<int, S> codes_{};
    std::array<std::array<Point, 62>, S> snapshot_{};
    std::string problem_;
    int seq_ = -1;
    bool fail(const std::string& msg) {
        problem_ = "MGS seq=" + std::to_string(seq_) + " " + msg;
        std::fprintf(stderr, "%s\n", problem_.c_str());
        return false;
    }
    static bool number(std::istringstream& stream, double& x) {
        std::string token;
        if (!(stream >> token)) return false;
        char *end = nullptr;
        x = std::strtod(token.c_str(), &end);
        return end != token.c_str() && *end == '\0';
    }
public:
    using Clock = std::chrono::steady_clock;
    using Tick = Clock::time_point;
    static double ms(Tick a, Tick b) {
        return std::chrono::duration<double,std::milli>(b-a).count();
    }
    const std::string& error() const { return problem_; }
    bool open(const std::string& dir) {
        steps_.open(dir + "/mgs_steps.csv");
        readback_.open(dir + "/mgs_p2.csv");
        steps_ << std::setprecision(17)
               << "k,t,seq,refresh,replanned,status,pipe_ms,rp_step_ms,e2e_ms,code1,code2,code3,code4,code5,"
                  "p2_max_error_m,p1_max_error_m,snapshot_t\n";
        readback_ << std::setprecision(17) << "seq,t,slot,code,source,obs_x,obs_y,max_error_m";
        for (int j=1; j<=61; ++j) readback_ << ",x" << j << ",y" << j;
        readback_ << '\n';
        return (steps_ && readback_) || fail("cannot open audit CSV");
    }
    bool close() {
        steps_.close();
        readback_.close();
        return (steps_ && readback_) || fail("closing audit CSV failed");
    }
    bool exchange(rp_observation& obs) {
        ++seq_;
        if (std::abs(obs.t - .05*seq_) > 1e-8) return fail("unexpected observation tick");
        const auto& e = obs.ego;
        std::ostringstream line;
        line << std::setprecision(17) << "MGS_OBS " << seq_ << ' ' << obs.t
             << ' ' << e.x << ' ' << e.y << ' ' << e.yaw << ' ' << e.vx << ' ' << e.vy << ' ' << e.r;
        for (int i=0; i<S; ++i) {
            const auto& a = obs.agents[i];
            if (obs.pred[i].valid) return fail("unexpected prepopulated forecast");
            line << ' ' << i+1 << ' ' << a.valid << ' ' << a.x << ' ' << a.y << ' ' << a.yaw
                 << ' ' << a.vx << ' ' << a.vy << ' ' << a.length << ' ' << a.width;
        }
        line << '\n';
        if (std::fputs(line.str().c_str(), stdout) < 0 || std::fflush(stdout) != 0)
            return fail("cannot send observation");
        // Parent owns timeout and cancellation for the synchronous simulator.
        char buf[16384];
        if (!std::fgets(buf, sizeof(buf), stdin)) return fail("pipe EOF");
        if (!std::strchr(buf, '\n')) return fail("partial or oversized response");
        std::istringstream in(buf);
        std::string tag;
        int seq;
        double t;
        if (!(in >> tag >> seq) || !number(in,t) || tag != "MGS_PRED" || seq != seq_ ||
            !std::isfinite(t) || std::abs(t-obs.t)>1e-8) return fail("bad header, sequence or timestamp");
        for (int i=0; i<S; ++i) {
            const auto& a = obs.agents[i];
            auto& out = obs.pred[i];
            out = {};
            int slot;
            int& code = codes_[i];
            if (!(in >> slot >> code) || slot != i+1 || code<0 || code>5 ||
                (a.valid != 0) != (code != 0)) return fail("slot, validity or code mismatch");
            if (code == 1) {
                Forecast f{};
                f.id = slot;
                f.t0 = obs.t;
                f.xy[0] = {a.x, a.y};
                for (int j=1; j<=25; ++j)
                    if (!number(in,f.xy[j].x) || !number(in,f.xy[j].y)) return fail("malformed forecast");
                if (align(out,a,i+1,obs.t,f,0.) != Result::ok) code = 3;
            }
            // For CV, Predictor::run_external extrapolates the current measured
            // world-frame velocity. For inactive slots it writes zero.
            for (int j=0; j<=61; ++j) {
                const double dt = .05*j;
                snapshot_[i][j] = !a.valid ? Point{0.,0.} :
                    out.valid ? Point{out.x[j], out.y[j]} : Point{a.x+dt*a.vx, a.y+dt*a.vy};
            }
        }
        if (in >> tag) return fail("unexpected extra data");
        return true;
    }
    // Timing stops before readback, checking, viewer recording and log I/O.
    bool record(int k, const rp_observation& obs, const rp_diag& diag, rp_status status,
                Tick start, Tick tx, Tick step, Tick end, const rp_planner* planner) {
        static const char *names[] = {"inactive","mgs","cv_history","cv_invalid","cv_control","cv_other"};
        const bool refresh = k%2==0;
        double p2[61*S*2]{}, p1[51*S*2]{};
        if (rp_get_last_prediction_slots(planner, S, p1, p2) != RP_OK) return fail("prediction readback failed");
        double err1=0., err2=0.;
        for (int i=0; i<S; ++i) {
            const auto& a=obs.agents[i];
            const auto& snap=snapshot_[i];
            double local=0.;
            for (int j=1; j<=61; ++j) {
                const auto p=p2 + 2*((j-1)*S+i);
                const double d=std::hypot(p[0]-snap[j].x,p[1]-snap[j].y);
                if (!std::isfinite(d)) return fail("nonfinite P2");
                local=std::max(local,d);
            }
            err2=std::max(err2,local);
            for (int j=0; j<=50; ++j) {
                const auto p=p1 + 2*(j*S+i);
                const int u=j+(refresh?0:1);
                const auto lo=snap[u/2], hi=snap[(u+1)/2];
                const double x=j==0 && a.valid ? a.x : .5*(lo.x+hi.x);
                const double y=j==0 && a.valid ? a.y : .5*(lo.y+hi.y);
                const double d=std::hypot(p[0]-x,p[1]-y);
                if (!std::isfinite(d)) return fail("nonfinite P1");
                err1=std::max(err1,d);
            }
            if (refresh && a.valid) {
                readback_ << seq_ << ',' << obs.t << ',' << i+1 << ',' << codes_[i] << ',' << names[codes_[i]]
                          << ',' << a.x << ',' << a.y << ',' << local;
                for (int j=0; j<61; ++j) {
                    const auto p=p2+2*(j*S+i);
                    readback_ << ',' << p[0] << ',' << p[1];
                }
                readback_ << '\n';
            }
        }
        steps_ << k << ',' << obs.t << ',' << seq_ << ',' << refresh << ',' << diag.replanned << ','
               << static_cast<int>(status) << ',' << (refresh ? ms(tx,step) : 0.) << ','
               << ms(step,end) << ',' << ms(start,end);
        for (const int code : codes_) steps_ << ',' << code;
        steps_ << ',' << err2 << ',' << err1 << ',' << .05*seq_ << '\n';
        if (!steps_ || !readback_) return fail("audit write failed");
        return (err1<1e-7 && err2<1e-7) || fail("downstream prediction mismatch");
    }
};
} // namespace mgs
