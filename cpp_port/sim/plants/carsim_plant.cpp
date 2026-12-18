#include "carsim_plant.hpp"
#include "fs_win.hpp"

#include <windows.h>
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

extern "C" {
#include "vs_deftypes.h"
#include "vs_api.h"
}

namespace rp_sim {

namespace {
constexpr double kPi = 3.14159265358979323846;
std::string g_carsim_err_buf;

int rp_carsim_err_cb(const char *fmt, ...) {
    if (!fmt) return 0;
    char buf[1024]{};
    va_list args;
    va_start(args, fmt);
    std::vsnprintf(buf, sizeof(buf) - 1, fmt, args);
    va_end(args);
    if (!g_carsim_err_buf.empty()) g_carsim_err_buf += " | ";
    g_carsim_err_buf += buf;
    return 0;
}

std::string to_win_sep(std::string p) {
    std::replace(p.begin(), p.end(), '/', '\\');
    return p;
}

} // namespace

CarSimPlant::CarSimPlant(std::string template_dir, bool keep_erd)
    : template_dir_(std::move(template_dir)), keep_erd_(keep_erd) {}

CarSimPlant::~CarSimPlant() {
    close(cur_t_);
}

bool CarSimPlant::prepare_run_files(double v0_kmh, double mu, double stop_time, std::string &err) {
    if (!ensure_directories(work_dir_)) {
        err = "无法创建 CarSim 临时工作目录 " + work_dir_;
        return false;
    }

    const std::string src_par = template_dir_ + "/carsim_input/Run_all.par";
    const std::string src_sim = template_dir_ + "/simfile.sim";
    std::ifstream fpar(src_par);
    if (!fpar) {
        err = "无法打开只读模板 Run_all.par: " + src_par;
        return false;
    }

    const std::string dst_par = work_dir_ + "/Run_all.par";
    std::ofstream opar(dst_par);
    if (!opar) {
        err = "无法写入临时 Run_all.par: " + dst_par;
        return false;
    }

    std::string line;
    bool hit_speed = false, hit_mu = false, hit_tstop = false;
    while (std::getline(fpar, line)) {
        if (line.rfind("SPEED_TARGET_CONSTANT ", 0) == 0) {
            opar << "SPEED_TARGET_CONSTANT " << v0_kmh << "\n";
            hit_speed = true;
        } else if (line.rfind("MU_ROAD_CONSTANT ", 0) == 0) {
            opar << "MU_ROAD_CONSTANT " << mu << "\n";
            hit_mu = true;
        } else if (line.rfind("TSTOP ", 0) == 0) {
            const double tstop = std::max(stop_time + 2.0, 50.0);
            opar << "TSTOP " << tstop << "\n";
            hit_tstop = true;
        } else {
            opar << line << "\n";
        }
    }
    opar.close();
    if (!hit_speed || !hit_mu || !hit_tstop) {
        err = "模板 Run_all.par 中未找到 SPEED_TARGET_CONSTANT / MU_ROAD_CONSTANT / TSTOP 字段";
        return false;
    }

    std::ifstream fsim(src_sim);
    if (!fsim) {
        err = "无法打开只读模板 simfile.sim: " + src_sim;
        return false;
    }

    simfile_path_ = to_win_sep(work_dir_ + "/simfile.sim");
    std::ofstream osim(simfile_path_);
    if (!osim) {
        err = "无法写入临时 simfile.sim: " + simfile_path_;
        return false;
    }

    const std::string out_dir_w = to_win_sep(work_dir_ + "/out");
    ensure_directories(out_dir_w);
    const std::string out_prefix_w = out_dir_w + "\\LastRun";
    const std::string dst_par_w = to_win_sep(dst_par);

    while (std::getline(fsim, line)) {
        if (line.rfind("SET_MACRO $(OUTPUT_PATH)$", 0) == 0) {
            osim << "SET_MACRO $(OUTPUT_PATH)$ " << out_dir_w << "\n";
        } else if (line.rfind("SET_MACRO $(OUTPUT_FILE_PREFIX)$", 0) == 0) {
            osim << "SET_MACRO $(OUTPUT_FILE_PREFIX)$ " << out_prefix_w << "\n";
        } else if (line.rfind("INPUT ", 0) == 0) {
            osim << "INPUT " << dst_par_w << "\n";
        } else {
            osim << line << "\n";
        }
    }
    osim.close();
    return true;
}

rp_ego_state CarSimPlant::parse_exports(const double ex[16]) {
    const double yaw_raw = ex[8] * kPi / 180.0;
    if (!has_yaw_) {
        last_yaw_raw_ = yaw_raw;
        yaw_unwrapped_ = yaw_raw - yaw_off_;
        has_yaw_ = true;
    } else {
        double d = yaw_raw - last_yaw_raw_;
        while (d > kPi) d -= 2.0 * kPi;
        while (d < -kPi) d += 2.0 * kPi;
        yaw_unwrapped_ += d;
        last_yaw_raw_ = yaw_raw;
    }
    rp_ego_state ego;
    ego.x = ex[0] - x_off_;
    ego.y = ex[1] - y_off_;
    ego.yaw = yaw_unwrapped_;
    ego.vx = ex[3] / 3.6;
    ego.vy = ex[4] / 3.6;
    ego.r = avz_ptr_ ? *avz_ptr_ : 0.0;
    return ego;
}

bool CarSimPlant::init(double x0, double y0, double v0_ms, double mu, double stop_time,
                       const std::string &work_dir, std::string &err) {
    close(cur_t_);
    work_dir_ = work_dir;
    g_carsim_err_buf.clear();
    has_yaw_ = false;
    x_off_ = 0.0;
    y_off_ = 0.0;
    yaw_off_ = 0.0;

    if (!prepare_run_files(v0_ms * 3.6, mu, stop_time, err)) {
        return false;
    }

    vs_set_error_message_function(rp_carsim_err_cb);
    char dll_path[FILENAME_MAX]{};
    if (vs_get_dll_path(simfile_path_.c_str(), dll_path)) {
        err = "CarSim vs_get_dll_path 失败 (" + simfile_path_ + "): " + g_carsim_err_buf;
        return false;
    }
    HMODULE dll = vs_load_library(dll_path);
    if (!dll) {
        err = std::string("CarSim vs_load_library 失败: ") + dll_path;
        return false;
    }
    dll_ = reinterpret_cast<void *>(dll);

    if (vs_get_api(dll, dll_path) || vs_get_api_extend(dll, dll_path)) {
        err = std::string("CarSim vs_get_api 绑定失败: ") + dll_path;
        close(0.0);
        return false;
    }
    vs_set_opt_error_dialog(0);

    int ni = 0, ne = 0;
    vs_real ts = 0.0, te = 0.0, dt_v = 0.0;
    vs_read_configuration(simfile_path_.c_str(), &ni, &ne, &ts, &te, &dt_v);
    if (vs_error_occurred()) {
        const char *msg = vs_get_error_message();
        err = std::string("CarSim 初始化失败: ") + (msg ? msg : g_carsim_err_buf);
        if (err.find("license") != std::string::npos || err.find("License") != std::string::npos ||
            err.find("cslm") != std::string::npos || err.find("Cslm") != std::string::npos) {
            err += " [请确认已后台启动 G:\\Carsim2020\\Programs\\cslm.exe -min]";
        }
        close(0.0);
        return false;
    }

    ts_ = ts;
    dt_ = (dt_v > 0.0) ? dt_v : 0.001;
    cur_t_ = ts_;

    vs_keyword_type kw = VS_KEYWORD_NULL;
    avz_ptr_ = vs_get_var_ptr2("AVZ", &kw, 0);
    if (!avz_ptr_) vs_clear_error_message();

    double ex[16]{};
    vs_copy_export_vars(ex);
    x_off_ = ex[0] - x0;
    y_off_ = ex[1] - y0;
    yaw_off_ = ex[8] * kPi / 180.0;
    active_ = true;
    return true;
}

bool CarSimPlant::step(double t_next, const rp_ctrl_output &ctrl,
                       rp_ego_state &ego_out, std::string &err) {
    if (!active_) {
        err = "CarSimPlant 未初始化";
        return false;
    }
    double imp[16]{};
    double ex[16]{};
    const double steer_deg = ctrl.u[0] * 180.0 / kPi;
    imp[0] = steer_deg;
    imp[1] = steer_deg;
    imp[2] = ctrl.u[1];
    imp[3] = ctrl.u[2];
    imp[4] = ctrl.u[3];
    imp[5] = ctrl.u[4];

    if (t_next <= cur_t_) {
        vs_copy_export_vars(ex);
        ego_out = parse_exports(ex);
        return true;
    }

    const int n_sub = std::max(1, static_cast<int>(std::llround((t_next - cur_t_) / dt_)));
    for (int k = 0; k < n_sub; ++k) {
        const double t_step = cur_t_ + dt_;
        const int rc = vs_integrate_io(t_step, imp, ex);
        cur_t_ = t_step;
        if (rc != 0 || vs_error_occurred()) {
            const char *msg = vs_get_error_message();
            err = std::string("CarSim 积分中断: ") + (msg ? msg : g_carsim_err_buf);
            return false;
        }
    }
    ego_out = parse_exports(ex);
    for (double v : {ego_out.x, ego_out.y, ego_out.yaw, ego_out.vx, ego_out.vy, ego_out.r}) {
        if (!std::isfinite(v)) {
            err = "CarSim 导出状态出现 NaN/Inf";
            return false;
        }
    }
    return true;
}

void CarSimPlant::close(double t_end) {
    if (active_) {
        vs_terminate_run(t_end > ts_ ? t_end : ts_);
        vs_free_all();
        active_ = false;
    }
    if (dll_) {
        vs_free_library(reinterpret_cast<HMODULE>(dll_));
        dll_ = nullptr;
    }
    avz_ptr_ = nullptr;
    if (!keep_erd_ && !work_dir_.empty()) {
        remove_tree_best_effort(work_dir_);
    }
}

} // namespace rp_sim
