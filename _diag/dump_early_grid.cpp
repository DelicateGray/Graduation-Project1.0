/* 诊断：把 build_early_risk_grid 的真实网格导出，用于校验 Python 复现。
 * 输入 CSV：第一行 ego_x，其后每行 "n,x0,y0,...,x(n-1),y(n-1)" 一条预测轨迹。 */
#include "early_risk_map.hpp"
#include "risk_planner_api.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

int main(int argc, char **argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s in.csv out.csv\n", argv[0]);
        return 2;
    }
    std::ifstream in(argv[1]);
    if (!in) return 3;
    std::string line;
    std::getline(in, line);
    const double ego_x = std::atof(line.c_str());

    std::vector<rp_polyline> paths;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string field;
        std::getline(ss, field, ',');
        const int n = std::atoi(field.c_str());
        rp_polyline p{};
        p.n = n;
        for (int k = 0; k < n; ++k) {
            std::getline(ss, field, ',');
            p.x[k] = std::atof(field.c_str());
            std::getline(ss, field, ',');
            p.y[k] = std::atof(field.c_str());
        }
        paths.push_back(p);
    }

    rp_risk_params pr{};
    pr.q = 5e-4;
    pr.b = 0.05;
    pr.c = 0.5;
    pr.a_base = 0.10;
    pr.sigma_min = 0.5;
    pr.normalize_max = 0;
    pr.grid = {-10.0, 120.0, -10.0, 10.0, 150, 60};
    std::vector<double> grid(static_cast<size_t>(pr.grid.nx) * pr.grid.ny);
    std::vector<double> xs(pr.grid.nx), ys(pr.grid.ny);
    const rp_status st = rp_core::build_early_risk_grid(&pr, paths.data(),
                                                        static_cast<int>(paths.size()), ego_x,
                                                        grid.data(), xs.data(), ys.data());
    if (st != RP_OK) {
        std::fprintf(stderr, "build failed %d\n", static_cast<int>(st));
        return 4;
    }
    std::ofstream out(argv[2]);
    out.precision(17);
    out << "peak," << pr.grid.nx << "," << pr.grid.ny << "\n";
    for (int i = 0; i < pr.grid.ny; ++i) {
        for (int j = 0; j < pr.grid.nx; ++j) {
            if (j) out << ',';
            out << grid[static_cast<size_t>(i) * pr.grid.nx + j];
        }
        out << '\n';
    }
    std::fprintf(stderr, "agents=%zu\n", paths.size());
    return 0;
}
