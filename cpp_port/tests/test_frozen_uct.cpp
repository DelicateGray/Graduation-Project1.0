#include "frozen_uct.hpp"
#include <cstdio>
#include <map>

using rp_core::FrozenUctResult;
using rp_core::MctsState;

namespace {
int failures = 0;

void check(bool ok, const char* why) {
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", why);
        ++failures;
    }
}

template <typename Edge>
FrozenUctResult run(int count, int horizon, int budget, Edge&& edge,
                    unsigned seed = 1, double exploration = 2., double scale = 1., bool certify = false) {
    const int legal[] = {0, 1, 2};
    std::mt19937 rng(seed);
    return rp_core::frozen_uct_search(MctsState{}, -1, legal, count, horizon, budget,
                                       .5, exploration, scale, rng, edge, certify, 1);
}

void failure_free_uct() {
    auto reward = [](const MctsState& s, int a, int, int, MctsState& out, bool& fail) {
        out = s;
        out.pose[0] = a;
        fail = false;
        return a == 0 ? 1. : -100.;
    };
    const auto exploit = run(2, 1, 20, reward, 2, 0.);
    const auto explore = run(2, 1, 20, reward, 2, 1e5);
    check(exploit.successful == 20 && exploit.root_visits[0] == 19, "UCT exploitation uses the mean");
    check(explore.root_visits[0] == 10 && explore.root_visits[1] == 10,
          "exploration can revisit feasible lower-return actions without bound pruning");
    check(explore.root_samples == explore.root_visits && explore.actions == std::vector<int>{0}
          && explore.value == 1., "positive returns, means and visits with no failures");
    const auto zero = run(2, 3, 0, reward);
    check(zero.actions == std::vector<int>({0, 0, 0}) && zero.value == 1.75 && zero.iterations == 2,
          "zero budget retains constant-action feasible baselines");
}

void exact_failure_prefix_and_backup() {
    // Root action 1 fails. Under root 0 the only complete suffix is 0,1:
    // the first constant rollout caches 0,0 and freezes its child action 0.
    // Later the rollout must skip that cached failure and find its sibling.
    for (unsigned seed = 0; seed < 8; ++seed) {
        std::map<std::vector<int>, int> evaluations;
        std::vector<std::vector<int>> prefixes(1);
        auto model = [&](const MctsState& s, int a, int, int depth, MctsState& out, bool& fail) {
            auto prefix = prefixes.at(static_cast<size_t>(s.pose[0]));
            check(s.pose[1] == 0., "never descend through a failed physical edge");
            prefix.push_back(a);
            check(++evaluations[prefix] == 1, "a cached transition is never evaluated again");
            fail = depth == 3 ? a == 0 : a == 1;
            out.pose[0] = static_cast<double>(prefixes.size());
            out.pose[1] = fail ? 1. : 0.;
            prefixes.push_back(prefix);
            // An enormous reward makes accepting/propagating a failed edge observable.
            return fail ? 1e9 : depth == 1 ? 3. : -1.;
        };
        const auto r = run(2, 3, 25, model, seed);
        check(r.frozen == 3 && r.successful == 22 && r.iterations == 25,
              "each new failure costs one attempt; cached failures waste no attempts");
        check(r.root_visits[1] == 1 && r.root_samples[1] == 0 && r.root_mean[1] == 0.,
              "a failed root edge cannot be selected again or contribute a value");
        check(r.root_visits[0] == 24 && r.root_samples[0] == 22 && r.root_mean[0] == 2.25,
              "no failed suffix updates the mean or its denominator at the parent");
        check(!r.infeasible && !r.numeric_error && r.actions == std::vector<int>({0, 0, 1})
              && r.value == 2.25 && r.states.back().pose[1] == 0., "publish the verified live sibling");
    }
}

void failed_at_any_depth() {
    const int horizon = 3;
    for (int fail_at = 1; fail_at <= horizon; ++fail_at) {
        int calls = 0;
        auto fails = [&](const MctsState&, int, int, int d, MctsState&, bool& failed) {
            ++calls;
            failed = d == fail_at;
            // A rejected transition has no defined reward.
            return failed ? std::numeric_limits<double>::quiet_NaN() : -1.;
        };
        const auto complete = run(2, horizon, 200, fails);
        const int frozen = 1 << fail_at;
        check(complete.infeasible && !complete.numeric_error && complete.frozen == frozen
              && complete.iterations == frozen && complete.successful == 0
              && complete.actions.empty() && calls == 2 * frozen - 2,
              "stop only after every continuation is blocked and no failure entered Value");
        calls = 0;
        const auto partial = run(2, horizon, 1, fails);
        check(!partial.infeasible && partial.actions.empty() && !partial.numeric_error,
              "one failed rollout leaves untested siblings available");
    }
}

void greedy_tail() {
    for (bool block_tail : {false, true}) {
        int first = -1;
        std::map<int, int> calls;
        auto model = [&](const MctsState& s, int a, int, int depth, MctsState& next, bool& fail) {
            const int id = 3 * static_cast<int>(s.pose[0]) + a + 1;
            check(++calls[id] == 1, "greedy extraction shares the same frozen-edge cache");
            if (depth == 1) first = a;
            next.pose[0] = id;
            next.pose[1] = depth == 2 ? (a != first) : s.pose[1];
            fail = depth == 3 && (next.pose[1] == 1. ? block_tail : a != first);
            return fail ? 1e10 : depth == 2 && a != first ? 2. : 1.;
        };
        const auto r = run(2, 3, 1, model);
        check(r.actions.size() == 3 && r.states.size() == 3 && r.actions[0] == first,
              "greedy completion stays under the recommended UCT prefix");
        if (block_tail) {
            check(r.actions == std::vector<int>(3, first) && r.value == 1.75,
                  "if the greedy suffix dies, fall back to the verified rollout");
        } else {
            check(r.actions[1] != first && r.value == 2.25,
                  "use the highest immediate legal reward at an unexpanded frontier");
        }
    }
}

void invalid_feasible_transition() {
    auto invalid = [](const MctsState&, int, int, int, MctsState& out, bool& failed) {
        failed = false;
        out.pose[0] = std::numeric_limits<double>::infinity();
        return 0.;
    };
    const auto r = run(2, 2, 10, invalid);
    check(r.numeric_error && r.actions.empty() && !r.infeasible && !r.frozen,
          "a nonfinite feasible model output is an error, not a collision");
}

void certified_sequence() {
    constexpr int horizon = 4;
    auto transition = [](int id, int a, int d, bool& failed, int& next) {
        next = 3 * id + a + 1;
        failed = next == 3 || next == 5 || (d == horizon && next % 11 == 0);
        return failed ? std::numeric_limits<double>::quiet_NaN() : -double((next * 7 + d) % 17);
    };
    double optimum = -std::numeric_limits<double>::infinity(), ck = 0.;
    auto enumerate = [&](auto&& self, int id, int d, double value, double discount, bool all_ck) -> void {
        if (d > horizon) {
            optimum = std::max(optimum, value);
            if (all_ck) ck = value;
            return;
        }
        for (int a = 0; a < 3; ++a) {
            int next;
            bool failed;
            const auto reward = transition(id, a, d, failed, next);
            if (!failed) self(self, next, d + 1, value + discount * reward, discount * .5, all_ck && a == 1);
        }
    };
    enumerate(enumerate, 0, 1, 0., 1., true);

    bool improved = false;
    for (unsigned seed = 0; seed < 12; ++seed) {
        std::map<int, int> calls;
        auto edge = [&](const MctsState& s, int a, int, int d, MctsState& out, bool& fail) {
            int next;
            const double reward = transition(static_cast<int>(s.pose[0]), a, d, fail, next);
            check(!s.pose[1] && ++calls[next] == 1, "proof neither re-evaluates cached edges nor extends failures");
            out.pose[0] = next;
            out.pose[1] = fail;
            return reward;
        };
        const auto legacy = run(3, horizon, 6, edge, seed);
        calls.clear();
        const auto fixed = run(3, horizon, 6, edge, seed, 2., 1., true);
        check(fixed.root_visits == legacy.root_visits && fixed.root_samples == legacy.root_samples &&
              fixed.root_mean == legacy.root_mean, "proof leaves UCT selection and backup unchanged");
        check(fixed.sequence_proven && !fixed.numeric_error && fixed.value == optimum &&
              fixed.baseline_value == ck && fixed.value >= fixed.witness_value &&
              fixed.witness_value >= legacy.value, "global result matches independent exhaustive enumeration");
        int id = 0;
        double replay = 0., discount = 1.;
        for (size_t k = 0; k < fixed.actions.size(); ++k) {
            int next;
            bool failed;
            replay += discount * transition(id, fixed.actions[k], static_cast<int>(k + 1), failed, next);
            check(!failed && fixed.states[k].pose[0] == next, "certificate sequence and states replay");
            discount *= .5;
            id = next;
        }
        check(fixed.actions.size() == horizon && replay == optimum, "certificate publishes its maximizing sequence");
        improved |= fixed.value > legacy.value;
    }
    check(improved, "certificate repairs a suboptimal UCT recommendation");
}
} // namespace

int main() {
    failure_free_uct();
    exact_failure_prefix_and_backup();
    failed_at_any_depth();
    greedy_tail();
    invalid_feasible_transition();
    certified_sequence();
    if (failures == 0) std::puts("frozen UCT tests passed");
    return failures == 0 ? 0 : 1;
}
