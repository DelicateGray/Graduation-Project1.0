    if (std::getenv("PROBE_EXACT")) {
        using State = std::array<double, 4>;
        using Path = std::array<int, 6>;
        if (H != 6) throw std::runtime_error("This probe expects six planning stages");
        const State start{ego_sd_xy[0], ego_sd_xy[1], ego_sd_xy[2], ego_sd_xy[3]};

        auto report = [&](const char *name, int root, const Path &path) {
            State state = start;
            std::array<double, 5> costs{};
            std::array<double, 6> lateral_endpoints{};
            double discount = 1.0;
            int previous_action = ctx.last_action;
            for (int stage = 0; stage < H; ++stage) {
                bool terminal = false;
                edge(state.data(), path[stage], previous_action, stage + 1, state.data(), terminal);
                if (terminal) {
                    std::printf("INFEASIBLE,%s,%d\n", name, root);
                    return;
                }
                for (size_t k = 0; k < costs.size(); ++k) costs[k] -= discount * edge_terms[k];
                previous_action = path[stage];
                discount *= C.gamma;
                lateral_endpoints[stage] = state[1];
            }
            std::printf("FULL,%s,%d", name, root);
            for (int action : path) std::printf(",%d", action);
            for (double cost : costs) std::printf(",%.9f", cost);
            for (double y : lateral_endpoints) std::printf(",%.9f", y);
            std::printf("\n");
        };

        for (int i = 0; i < n_legal; ++i) {
            const int root = legal_idx[i];
            double best = -std::numeric_limits<double>::infinity();
            Path best_path{}, candidate{};
            auto search = [&](auto &&self, int depth, const State &state, int previous_action,
                              double gain, double discount) -> void {
                if (depth == H) {
                    if (gain > best) {
                        best = gain;
                        best_path = candidate;
                    }
                    return;
                }
                for (int j = 0; j < n_legal; ++j) {
                    const int action = legal_idx[j];
                    if (depth == 0 && action != root) continue;
                    bool terminal = false;
                    State next;
                    const double reward = edge(state.data(), action, previous_action,
                                               depth + 1, next.data(), terminal);
                    const double upper_bound = gain + discount * reward;
                    // All future rewards are nonpositive. Only prune when no completion can win.
                    if (terminal || upper_bound <= best) continue;
                    candidate[depth] = action;
                    self(self, depth + 1, next, action, upper_bound, discount * C.gamma);
                }
            };
            search(search, 0, start, ctx.last_action, 0.0, 1.0);
            if (std::isfinite(best)) report("best", root, best_path);
        }
        report("straight", 1, Path{1, 1, 1, 1, 1, 1});
        report("left3_right3", 4, Path{4, 4, 4, 7, 7, 7});
    }
