#include "../src/bounded_search.hpp"
#include "../src/depth_first_proof.hpp"
#include "../src/lane_deviation.hpp"
#include <cmath>
#include <cstdio>
#include <random>
#include <set>

namespace {
int failures = 0;
void check(bool ok, const char* label) {
    if (!ok) { std::fprintf(stderr, "FAIL %s\n", label); ++failures; }
}
constexpr int actions[] = {1, 4, 7}; // CK, CL, CR
using State = rp_core::MctsState;
constexpr State initial{};

template <class Edge>
rp_core::BoundedSearchResult search(const State& state, int previous, const int* legal,
                                    int count, int horizon, int budget, double gamma, Edge&& edge,
                                    double exploration = 2., double scale = 1., unsigned seed = 42) {
    std::mt19937 rng(seed);
    return rp_core::bounded_search(state, previous, legal, count, horizon, budget, gamma,
                                   exploration, scale, rng, edge);
}

// The proof tests need one specific sampled root and two still untested roots.
rp_core::BoundedSearchResult proof_seed(int first, double value) {
    rp_core::BoundedSearchResult seed;
    seed.root_lower.fill(rp_core::BoundedSearchResult::missing);
    seed.root_lower[first] = value;
    seed.root_upper.fill(rp_core::BoundedSearchResult::missing);
    for (int a : actions) seed.root_upper[a] = 0.;
    seed.root_upper[first] = value;
    seed.lower = value;
    seed.actions = {first};
    State next{};
    next.pose[0] = first;
    seed.states = {next};
    return seed;
}

void test_lane_distance() {
    const rp_core::LaneDeviation road(3.5, 5.25, 1.85);
    auto step = [&](double previous, double ds, double a, double b) {
        return road.advance(previous, ds, a, b, road.nearest_error(b));
    };
    auto near = [](double a, double b) { return std::fabs(a - b) < 1e-10; };
    for (double sign : {-1., 1.}) {
        // Only the distance after exiting the center band is counted.
        double distance = step(0., 10., 0., sign);
        check(near(distance, 7.), "partial center-band exit");
        check(near(step(distance, 8., sign, sign), 15.), "successive stages retain deviation distance");
        check(near(step(distance, 0., sign, sign), distance), "stationary vehicle adds no distance");
        check(near(step(40., 13., sign, 3.3*sign), 0.), "entering an outer center band clears history");
        const double full = step(40., 15., sign, 4.*sign);
        const double split = step(step(40., 11.5, sign, 3.3*sign), 3.5, 3.3*sign, 4.*sign);
        check(near(full, 1.) && near(full, split), "crossing a complete center band resets at both sample rates");
    }
    check(near(road.cost(1., 10., 0.), 2. * road.cost(1., 0., 0.)), "10 m off center doubles centering cost");
    check(near(road.cost(0., 80., 3.5), 3.5*3.5), "outer center retains the original external reference penalty");
    check(near(rp_core::LaneDeviation(3.5, 3.5, 1.85).nearest_error(3.5), 3.5),
          "exclude centers where the full-width vehicle cannot fit");
}

void test_proof_boundaries() {
    int calls = 0;
    auto ties = [&](const State&, int a, int, int, State& y, bool& failed) {
        ++calls;
        y.pose[0] = a;
        failed = false;
        return -1.0;
    };
    const auto original = proof_seed(7, -1.);
    for (int cap : {0, 2, 3, 4}) {
        auto r = original;
        calls = 0;
        rp_core::depth_first_proof(r, initial, -1, actions, 3, 1, cap, 1., ties);
        check(r.actions == original.actions && r.actions.front() == 7 && r.states == original.states,
              "tie retains Phase A witness even when DFS encounters a different tied path first");
        check(!r.proof_improved && r.proof_edges == calls && calls == std::min(cap, 3),
              "budget counts only evaluated edges, including the final edge");
        check(r.proof_complete == (cap >= 3) && r.sequence_proven == (cap >= 3),
              "finishing on the last permitted edge is a valid proof");
        check(r.upper == (cap >= 3 ? r.lower : original.upper), "interrupted proof keeps Phase A upper");
    }
    auto increasing = [](const State&, int a, int, int, State& y, bool& failed) {
        y.pose[0] = a;
        failed = false;
        return a == 1 ? -4.0 : a == 4 ? -1.0 : std::nextafter(-1.0, 0.0);
    };
    auto seed = proof_seed(1, -4.);
    auto partial = seed;
    rp_core::depth_first_proof(partial, initial, -1, actions, 3, 1, 2, 1., increasing);
    check(partial.actions.front() == 4 && partial.states.front().pose[0] == 4 && partial.lower == -1.0
          && partial.proof_improved && partial.upper == seed.upper && !partial.sequence_proven
          && !partial.first_action_proven, "keep a strictly better leaf discovered just before interruption");
    rp_core::depth_first_proof(seed, initial, -1, actions, 3, 1, 3, 1., increasing);
    check(seed.actions.front() == 7 && seed.sequence_proven && seed.lower == std::nextafter(-1.0, 0.0)
          && seed.upper == seed.lower, "one-ULP improvement must update the witness and certificate");

    auto blocked = [](const State&, int, int, int, State&, bool& failed) {
        failed = true;
        return -8000.0;
    };
    const auto open = search(initial, -1, actions, 3, 2, 1, 1., blocked);
    for (int cap : {2, 3}) {
        auto r = open;
        rp_core::depth_first_proof(r, initial, -1, actions, 3, 2, cap, 1., blocked);
        check(r.proof_edges == cap && r.infeasible == (cap == 3) && r.proof_complete == (cap == 3)
              && !r.sequence_proven && !r.first_action_proven && r.actions.empty(),
              "only exhaustive failure certifies infeasibility; failed edges count toward cap");
    }
    for (int error = 0; error < 4; ++error) {
        auto invalid = [=](const State&, int, int, int, State& y, bool& failed) {
            failed = error == 3;
            if (error >= 2) y.pose[0] = std::numeric_limits<double>::quiet_NaN();
            return error == 0 ? 1.0 : error == 1 ? std::numeric_limits<double>::infinity() : -1.0;
        };
        auto r = open;
        rp_core::depth_first_proof(r, initial, -1, actions, 3, 2, 120, 1., invalid);
        check(r.numeric_error && !r.proof_complete && !r.infeasible && !r.sequence_proven,
              "positive rewards, nonfinite feasible returns and nonfinite states invalidate proof");
    }
}

void test_uct_selection() {
    // Each first action has a constant return, charged only at the horizon.
    // All unfinished branches retain an upper bound of zero during this test.
    constexpr int horizon = 5;
    auto edge = [](const State& x, int a, int, int depth, State& y, bool& failed) {
        failed = false;
        y.pose[0] = depth == 1 ? a : x.pose[0];
        if (depth < horizon) return 0.;
        return y.pose[0] == 1 ? -1. : y.pose[0] == 4 ? -3. : -5.;
    };
    auto visits = [](const rp_core::BoundedSearchResult& r) {
        return std::array<int, 3>{{r.root_visits[1], r.root_visits[4], r.root_visits[7]}};
    };
    auto run = [&](double exploration, double scale) {
        return search(initial, -1, actions, 3, horizon, 15, 1., edge, exploration, scale);
    };
    const auto exploit = run(0., 1.);
    const auto standard = run(2., 1.);
    const auto scaled = run(2., 10.);
    check(visits(exploit) == std::array<int, 3>{{13, 1, 1}}, "zero exploration revisits the best mean");
    check(visits(standard) == std::array<int, 3>{{12, 2, 1}}, "UCT balances mean and visit-count bonus");
    check(visits(scaled) == std::array<int, 3>{{6, 5, 4}}, "return normalization changes UCT allocation");
    check(standard.root_mean[1] == -1. && standard.root_mean[4] == -3. && standard.root_mean[7] == -5.,
          "UCT statistics retain the unscaled discounted return");

    std::set<int> sampled;
    for (unsigned seed = 0; seed < 24; ++seed) {
        const auto first = search(initial, -1, actions, 3, horizon, 1, 1., edge, 2., 1., seed);
        const auto repeat = search(initial, -1, actions, 3, horizon, 1, 1., edge, 2., 1., seed);
        check(first.recommendation.actions.size() == horizon &&
              first.recommendation.actions == repeat.recommendation.actions,
              "a fixed seed reproduces the single-expansion rollout");
        if (!first.recommendation.actions.empty()) sampled.insert(first.recommendation.actions.front());
    }
    check(sampled.size() == 3, "random expansion can select each legal first action");
    const auto baseline = search(initial, -1, actions, 3, horizon, 0, 1., edge);
    check(visits(baseline) == std::array<int, 3>{{1, 1, 1}} && baseline.recommendation.value == -1.,
          "zero budget preserves the constant-action baseline for every root");
}

void test_mean_recommendation() {
    constexpr int legal[] = {1, 4};
    constexpr int horizon = 4;
    auto edge = [](const State& x, int a, int, int depth, State& y, bool& failed) {
        failed = false;
        y.pose[0] = depth == 1 ? a : x.pose[0];
        y.pose[1] = 10. * x.pose[1] + a;
        if (depth < horizon) return 0.;
        if (y.pose[0] == 1) return -2.;       // Every continuation is equally good.
        return y.pose[1] == 4444. ? -1. : -20.; // One exceptional sample.
    };
    auto r = search(initial, -1, legal, 2, horizon, 9, 1., edge, 100.);
    const auto recommendation = r.recommendation;
    const double good_samples = (r.root_mean[4] + 20.) * r.root_visits[4] / 19.;
    check(good_samples > 0. && good_samples < r.root_visits[4] &&
          std::fabs(good_samples - std::round(good_samples)) < 1.e-10,
          "risky root backs up both the exceptional and poor samples into its visit-count mean");
    check(r.root_mean[1] == -2. && r.root_mean[4] < -2. && r.root_upper[1] >= r.lower && r.lower == -1. &&
          !r.actions.empty() && r.actions.front() == 4, "rare best sample differs from highest-mean root");
    check(recommendation.actions.size() == horizon && recommendation.actions.front() == 1 &&
          recommendation.value == -2., "execution selects mean return over the best leaf");
    const auto before = r.proof_edges;
    rp_core::depth_first_proof(r, initial, -1, legal, 2, horizon, 100, 1., edge);
    check(r.proof_edges > before && r.sequence_proven && r.lower == -1. &&
          r.recommendation.actions == recommendation.actions && r.recommendation.states == recommendation.states &&
          r.recommendation.value == recommendation.value, "DFS certifies the witness without replacing the UCT decision");

    auto near_tie = [](const State& x, int a, int, int depth, State& y, bool& failed) {
        failed = false;
        y.pose[0] = depth == 1 ? a : x.pose[0];
        return depth < horizon ? 0. : y.pose[0] == 1 ? -2. : -2. + 5e-10;
    };
    const auto even = search(initial, -1, legal, 2, horizon, 2, 1., near_tie);
    const auto odd = search(initial, -1, legal, 2, horizon, 3, 1., near_tie);
    check(even.root_visits[1] == even.root_visits[4] && !even.recommendation.actions.empty() &&
          even.recommendation.actions.front() == 1, "mean tie within tolerance uses legal order at equal visits");
    check(odd.root_visits[4] > odd.root_visits[1] && !odd.recommendation.actions.empty() &&
          odd.recommendation.actions.front() == 4, "mean tie within tolerance prefers the more visited action");
}

void test_dominated_prefix() {
    constexpr int legal[] = {1, 4};
    bool explored_dominated_switch = false;
    auto edge = [&](const State& x, int a, int, int depth, State& y, bool& failed) {
        failed = false;
        y.pose[0] = depth == 1 ? a : x.pose[0];
        if (depth > 1 && y.pose[0] == 4 && a != 4) explored_dominated_switch = true;
        return depth == 1 && a == 4 ? -100. : -1.;
    };
    const auto r = search(initial, -1, legal, 2, 5, 18, 1., edge, 10000.);
    check(!explored_dominated_switch && r.root_visits[4] == 1 && r.root_upper[4] <= -100.,
          "even a large exploration bonus cannot reopen a prefix below the feasible bound");
}

void test_dominated_recommendation() {
    constexpr int legal[] = {1, 4};
    constexpr int horizon = 4;
    for (const double stable : {-2., -1.}) {
        auto edge = [&](const State& x, int a, int, int depth, State& y, bool& failed) {
            failed = false;
            y.pose[0] = depth == 1 ? a : x.pose[0];
            y.pose[1] = 10. * x.pose[1] + a;
            if (y.pose[0] == 1) return depth == 1 ? stable : 0.;
            if (depth < horizon) return 0.;
            return y.pose[1] == 4444. ? -1. : -20.;
        };
        const auto r = search(initial, -1, legal, 2, horizon, 8, 1., edge, 100.);
        check(r.lower == -1. && r.root_upper[1] == stable && r.root_mean[1] > r.root_mean[4],
              "high-mean root is bounded by its unavoidable first-stage cost");
        const int expected = stable < r.lower ? 4 : 1;
        check(!r.recommendation.actions.empty() && r.recommendation.actions.front() == expected,
              "recommendation excludes strictly dominated roots but keeps equally good ones");
    }
}

void test_legal_actions_and_frozen_edges() {
    auto allowed = [](const State& x, int a) {
        return x.pose[0] == 0. ? a != 7 : a == x.pose[0];
    };
    for (int budget : {0, 2, 32}) {
        int illegal_calls = 0, failed_calls = 0;
        auto edge = [&](const State& x, int a, int, int depth, State& y, bool& failed) {
            if (!allowed(x, a)) ++illegal_calls;
            y.pose[0] = a;
            failed = depth == 2 && a == 4;
            if (failed) { ++failed_calls; return -8000.; }
            return -1.;
        };
        std::mt19937 rng(17);
        const auto r = rp_core::bounded_search(initial, -1, actions, 3, 3, budget, 1., 2., 1., rng, edge, allowed);
        check(illegal_calls == 0 && r.root_visits[7] == 0 && r.root_mean[1] == -3. &&
              r.root_mean[4] == -8001. &&
              r.root_upper[7] == rp_core::BoundedSearchResult::missing,
              "unavailable actions consume neither a physical edge evaluation nor a UCT visit");
        check(failed_calls == 1 && r.frozen == 1 && r.root_failures[4] == 1 &&
              r.recommendation.actions == std::vector<int>({1, 1, 1}),
              "a physical failure on an allowed action is frozen once and excluded from the recommendation");
    }
}

void test_unvisited_continuation() {
    constexpr int legal[] = {1, 4};
    for (bool dead_end : {false, true}) {
        bool saw_failed_suffix = false;
        auto edge = [&](const State& x, int a, int, int depth, State& y, bool& failed) {
            y.pose[0] = depth == 1 ? a : x.pose[0];
            y.pose[1] = depth == 2 ? a : x.pose[1];
            failed = depth == 3 && dead_end && x.pose[1] != x.pose[0];
            if (failed) { saw_failed_suffix = true; return -8000.; }
            return depth == 2 && a != x.pose[0] ? -0.5 : -1.;
        };
        auto r = search(initial, -1, legal, 2, 3, 1, 1., edge);
        const auto& path = r.recommendation;
        check(path.actions.size() == 3 && path.states.size() == 3, "one sampled root has a full recommendation");
        if (path.actions.size() != 3 || path.states.size() != 3) continue;
        if (dead_end) {
            check(saw_failed_suffix && path.actions[1] == path.actions[0] && path.value == -3.,
                  "greedy suffix that reaches a frozen dead end falls back to the feasible rollout");
        } else {
            check(path.actions[1] != path.actions[0] && path.value == -2.5,
                  "an unvisited continuation chooses the best feasible single-step reward");
        }
        check(r.root_visits[1] + r.root_visits[4] == 1,
              "rollout and extraction do not add fictitious UCT visits");
    }
}

void test_discounted_backup() {
    auto edge = [](const State&, int, int, int depth, State&, bool& failed) {
        failed = false;
        return -static_cast<double>(1 << (depth - 1));
    };
    const auto r = search(initial, -1, actions, 3, 3, 3, 0.5, edge);
    for (int a : actions) {
        check(r.root_visits[a] == 1 && r.root_mean[a] == -3.,
              "root mean includes each rollout reward at its own discount");
    }
}

void test_mean_below_root() {
    constexpr int legal[] = {1, 4};
    constexpr int horizon = 5;
    auto edge = [](const State& x, int a, int, int depth, State& y, bool& failed) {
        failed = depth == 1 && a != 1;
        y.pose[0] = 10. * x.pose[0] + a;
        y.pose[1] = depth == 2 ? a : x.pose[1];
        if (failed) return -8000.;
        if (depth < horizon) return 0.;
        if (y.pose[1] == 1) return -2.;
        return y.pose[0] == 14444. ? -1. : -20.;
    };
    auto r = search(initial, -1, legal, 2, horizon, 14, 1., edge, 100.);
    check(r.actions.size() == horizon && r.recommendation.actions.size() == horizon &&
          r.actions.front() == 1 && r.recommendation.actions.front() == 1 &&
          r.actions[1] == 4 && r.lower == -1. && r.recommendation.actions[1] == 1 &&
          r.recommendation.value == -2., "mean-return policy also selects the continuation below the root");
}

// Abstract search oracle: actions 1, 4, 7 are labels here.
// Put a very large soft cost on its second edge to catch score-based freezing.
void test_late_switch() {
    std::set<int> tested;
    bool unique = true;
    auto edge = [&](const State& x, int a, int, int d, State& y, bool& failed) {
        const int parent = static_cast<int>(x.pose[0]), code = 10 * parent + a;
        unique &= tested.insert(code).second;
        y.pose[0] = code;
        failed = (d == 1 && a != 1) || (d == 2 && a != 4) || (d == 3 && a != 7);
        if (failed) return -1.0; // event flag is authoritative regardless of reward
        return d == 2 ? -10000.0 : 0.0;
    };
    for (int budget : {0, 1, 3, 30}) {
        tested.clear();
        const auto r = search(initial, -1, actions, 3, 3, budget, 0.7, edge);
        check(unique, "frozen edges are evaluated at most once in one snapshot");
        if (budget <= 3) {
            check(!r.infeasible && r.actions.empty() && r.recommendation.actions.empty(),
                  "failed rollout keeps CK's other moves open and yields no executable plan");
        } else {
            check(r.actions == std::vector<int>({1, 4, 7}), "tree discovers two required switches");
            check(r.recommendation.actions == r.actions && r.recommendation.states == r.states,
                  "recommendation uses only the feasible continuation of the partially failed root");
            check(r.discovery_depth == 3 && r.states.back().pose[0] == 147, "winning leaf has exact provenance");
            check(r.lower == -7000.0 && r.upper == r.lower && r.sequence_proven,
                  "large soft penalty stays selectable and can be certified optimal");
            check(r.first_action_proven && !r.infeasible, "first action certification");
            check(r.root_failures[1] > 0 && std::isfinite(r.worst_failed_return[1]),
                  "CK retains failure evidence separately from its feasible witness");
        }
    }

    auto blocked = [](const State& x, int a, int, int d, State& y, bool& failed) {
        y.pose[0] = 10 * x.pose[0] + a;
        failed = d == 2;
        return -2.0;
    };
    const auto partial = search(initial, -1, actions, 3, 3, 3, 1.0, blocked);
    const auto full = search(initial, -1, actions, 3, 3, 500, 1.0, blocked);
    check(!partial.infeasible && partial.actions.empty(), "untested continuations prevent false infeasibility");
    check(full.infeasible && full.frozen == 9 && full.actions.empty(), "all continuations proved infeasible");
}

void test_bounds_against_enumeration() {
    constexpr int H = 4;
    constexpr double gamma = 0.7;
    for (int scenario = 0; scenario < 6; ++scenario) {
        auto edge = [=](const State& x, int a, int prev, int d, State& y, bool& failed) {
            const int code = 10 * static_cast<int>(x.pose[0]) + a;
            y.pose[0] = code;
            failed = (code + d * scenario) % 11 == 0;
            return failed ? -8000.0 : -static_cast<double>((code * 5 + scenario * d + (a != prev) * 3) % 29);
        };
        std::array<double, 9> exact;
        exact.fill(rp_core::BoundedSearchResult::missing);
        auto enumerate = [&](auto&& self, const State& x, int first, int prev, int d, double prefix, double disc) -> void {
            for (int a : actions) {
                State y{};
                bool fail = false;
                const double value = prefix + disc * edge(x, a, prev, d, y, fail);
                if (fail) continue;
                const int root = (d == 1) ? a : first;
                if (d == H) exact[root] = std::max(exact[root], value);
                else self(self, y, root, a, d + 1, value, disc * gamma);
            }
        };
        enumerate(enumerate, initial, -1, -1, 1, 0., 1.);
        const double optimal = *std::max_element(exact.begin(), exact.end());
        const auto seed = search(initial, -1, actions, 3, H, 1, gamma, edge);
        for (int cap = 0; cap <= 120; ++cap) {
            auto r = seed;
            rp_core::depth_first_proof(r, initial, -1, actions, 3, H, cap, gamma, edge);
            check(!r.numeric_error && r.proof_edges <= cap && r.lower <= optimal && optimal <= r.upper,
                  "DFS preserves oracle bounds at every interruption point");
            if (r.sequence_proven) check(r.lower == optimal && r.upper == optimal, "certified DFS matches enumeration");
            if (r.first_action_proven) check(exact[r.actions.front()] == optimal, "certified first action matches enumeration");
            for (int a : actions) check(r.root_lower[a] <= exact[a] && exact[a] <= r.root_upper[a],
                                        "merged per-action bounds enclose oracle even for pruned roots");
            if (!r.actions.empty()) {
                State x{}, y{};
                double total = 0.0, disc = 1.0;
                int prev = -1;
                for (int d = 1; d <= H; ++d) {
                    bool failed = false;
                    const int a = r.actions[d - 1];
                    total += disc * edge(x, a, prev, d, y, failed);
                    check(!failed && r.states[d - 1] == y, "joint certificate witness replays exactly");
                    x = y; prev = a; disc *= gamma;
                }
                check(total == r.lower, "Phase B witness achieves its reported lower bound");
            }
            if (cap == 120) check(r.sequence_proven && r.lower == optimal, "full DFS certifies each oracle case");
        }
        double last_lower = rp_core::BoundedSearchResult::missing, last_upper = 0.0;
        std::set<int> previous_edges;
        int growing_snapshots = 0;
        for (int budget = 1; budget <= 130; ++budget) {
            std::set<int> evaluated;
            auto observed = [&](const State& x, int a, int prev, int depth, State& y, bool& failed) {
                const double reward = edge(x, a, prev, depth, y, failed);
                evaluated.insert(static_cast<int>(y.pose[0]));
                return reward;
            };
            const auto r = search(initial, -1, actions, 3, H, budget, gamma, observed);
            // Different budgets can end on different greedy suffixes. Bounds
            // may only shrink when all the previous evidence is still present.
            if (std::includes(evaluated.begin(), evaluated.end(), previous_edges.begin(), previous_edges.end())) {
                check(r.lower >= last_lower && r.upper <= last_upper, "bounds tighten on nested evaluation snapshots");
                if (evaluated.size() > previous_edges.size()) ++growing_snapshots;
            }
            previous_edges.swap(evaluated);
            check(r.lower <= optimal && optimal <= r.upper, "global certificate encloses oracle");
            for (int a : actions) check(r.root_lower[a] <= exact[a] && exact[a] <= r.root_upper[a],
                                         "every action bound encloses its exact optimum");
            if (!r.actions.empty()) {
                int prev = -1;
                State x{}, y{};
                double total = 0.0, disc = 1.0;
                for (int d = 1; d <= H; ++d) {
                    bool failed = false;
                    int a = r.actions[d - 1];
                    total += disc * edge(x, a, prev, d, y, failed);
                    check(!failed && r.states[d - 1] == y, "replay exactly matches winning witness");
                    prev = a;
                    x = y;
                    disc *= gamma;
                }
                check(total == r.lower, "witness realizes reported lower bound");
                if (r.first_action_proven) check(exact[r.actions.front()] == optimal, "certified first action is optimal");
            }
            const auto& decision = r.recommendation;
            check(decision.actions.size() == r.actions.size() && decision.states.size() == decision.actions.size(),
                  "every feasible snapshot has a complete executable recommendation");
            if (decision.actions.size() == H && decision.states.size() == H) {
                State x{};
                int previous = -1;
                double value = 0., discount = 1.;
                for (int d = 0; d < H; ++d) {
                    State next{};
                    bool failed = false;
                    const int a = decision.actions[d];
                    value += discount * edge(x, a, previous, d + 1, next, failed);
                    check(!failed && next == decision.states[d], "recommended continuation replays without a frozen edge");
                    x = next;
                    previous = a;
                    discount *= gamma;
                }
                check(value == decision.value && value <= r.lower, "reported policy value belongs to the executed path");
            }
            last_lower = r.lower;
            last_upper = r.upper;
            if (budget == 130) check(r.sequence_proven && r.lower == optimal, "finite tree eventually certifies optimum");
        }
        check(growing_snapshots > 1, "the oracle exercises more than one growing evaluation snapshot");
    }
}

void test_direction_history() {
    for (int lateral : {-1, 1}) {
        State state;
        check(state.accept_direction(lateral) && state.accept_direction(0) && state.accept_direction(0),
              "longitudinal and keep actions preserve the first commanded direction");
        check(!state.accept_direction(-lateral) && state.accept_direction(lateral),
              "opposite action is infeasible in either order");
        auto& path = state.traversal;
        check(path.advance(lateral * 0.3, 3.5) && path.advance(-lateral * 0.1, 3.5),
              "within-lane lateral corrections remain feasible");
        check(path.advance(lateral * 1.76, 3.5) && path.advance(lateral * 1.75, 3.5)
              && !path.advance(lateral * 1.70, 3.5),
              "keep action cannot cross back after entering the adjacent lane");

        State off_center;
        off_center.start_lateral_path(lateral * 1.88, 3.5);
        State inward = off_center, outward = off_center;
        check(inward.accept_lane_target(0.) && !inward.accept_lane_target(lateral * 3.5),
              "keep towards center then lane change back is a reversal from an offset root");
        check(outward.accept_lane_target(lateral * 3.5) && !outward.accept_lane_target(0.),
              "lane change then keep towards root center reverses the requested targets");
        check(inward.accept_lane_target(0.) && inward.accept_lane_target(-lateral * 3.5),
              "passing through successive centers in the same direction is feasible");
        State centered;
        centered.start_lateral_path(lateral * 0.20, 3.5);
        check(centered.accept_lane_target(0.) && centered.accept_lane_target(lateral * 3.5)
              && centered.accept_lane_target(lateral * 3.5),
              "minor centering errors and repeated target centers preserve lane change choices");
    }
    // The old winning path L,K,R would score zero. The best feasible path
    // starts left despite the preceding cycle's right action and costs two.
    auto edge = [](const State& x, int a, int, int d, State& y, bool& failed) {
        y = x;
        failed = !y.accept_direction(a == 4 ? 1 : a == 7 ? -1 : 0);
        constexpr int preferred[] = {4, 1, 7};
        constexpr double alternative[] = {-8., -4., -2.};
        return a == preferred[d-1] ? 0. : alternative[d-1];
    };
    for (int cap : {1, 128}) {
        auto r = search(initial, 7, actions, 3, 3, cap, 1., edge);
        if (cap == 1) rp_core::depth_first_proof(r, initial, 7, actions, 3, 3, 128, 1., edge);
        check(r.sequence_proven && r.lower == -2. && r.actions[0] == 4 && r.actions[1] == 1 &&
              r.actions[2] != 7, "search and proof use the same single-direction path history");
    }
}
} // namespace

int main() {
    test_lane_distance();
    test_proof_boundaries();
    test_uct_selection();
    test_mean_recommendation();
    test_dominated_prefix();
    test_dominated_recommendation();
    test_legal_actions_and_frozen_edges();
    test_unvisited_continuation();
    test_discounted_backup();
    test_mean_below_root();
    test_late_switch();
    test_bounds_against_enumeration();
    test_direction_history();
    auto overflow = [](const State&, int, int, int, State&, bool& failed) {
        failed = false;
        return -std::numeric_limits<double>::max();
    };
    auto invalid = search(initial, -1, actions, 3, 2, 9, 1., overflow);
    check(invalid.numeric_error && !invalid.infeasible, "return overflow cannot prove infeasibility");
    if (failures == 0) std::puts("bounded search oracle and failure-prefix tests passed");
    return failures != 0;
}
