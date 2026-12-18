// Link-time probe of the actual map inputs in the production first frame.
#include "risk_planner_api.h"
#include <array>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

extern "C" rp_status __real_rp_risk_build_grid(const rp_risk_params*, const rp_polyline*, int,
                                                double, double*, double*, double*);

extern "C" rp_status __wrap_rp_risk_build_grid(const rp_risk_params* par, const rp_polyline* paths,
                                               int count, double ego_x, double* grid, double* xs, double* ys) {
    const auto status = __real_rp_risk_build_grid(par, paths, count, ego_x, grid, xs, ys);
    static bool saved = false;
    if (status != RP_OK || saved) return status;
    saved = true;
    const std::string dir = std::getenv("PARITY_TMP");
    std::ofstream points(dir+"/predictions.csv"), nodes(dir+"/nodes.csv"), queries(dir+"/queries.csv");
    points << std::setprecision(17) << "time_s,x1,y1,x2,y2,x3,y3\n";
    nodes << std::setprecision(17) << "x,y,all,actor1,actor2,actor3\n";
    queries << std::setprecision(17) << "time_s,x,y,all,actor1,actor2,actor3\n";
    for(int k=0; k<paths[0].n; ++k) {
        points << 0.05*k;
        for(int a=0; a<3; ++a) points << ',' << paths[a].x[k] << ',' << paths[a].y[k];
        points << '\n';
    }
    const int nx=par->grid.nx, ny=par->grid.ny;
    std::array<std::vector<double>,3> maps;
    for(int a=0; a<3; ++a) {
        maps[a].resize(nx*ny);
        if (__real_rp_risk_build_grid(par, paths+a, 1, ego_x, maps[a].data(), nullptr, nullptr) != RP_OK)
            std::abort();
    }
    for(int ix=0; ix<nx; ++ix) for(int iy=0; iy<ny; ++iy) {
        const int k=iy*nx+ix;
        nodes << xs[ix] << ',' << ys[iy] << ',' << grid[k];
        for(const auto &m : maps) nodes << ',' << m[k];
        nodes << '\n';
    }
    for(int k=0; k<=60; ++k) {
        const double t=k*.05, x=ego_x+(60./3.6)*t, y=0;
        const auto sample=[&](const double* g){ return rp_risk_sample_bilinear(g,ny,nx,xs,ys,x,y); };
        queries << t << ',' << x << ',' << y << ',' << sample(grid);
        for(const auto &m : maps) queries << ',' << sample(m.data());
        queries << '\n';
    }
    return status;
}
