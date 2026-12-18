#pragma once

#include "plant_interface.hpp"

namespace rp_sim {

/* 外部 CarSim 2020 C API 动力学后端（通过 vs_get_api / carsim_64.dll 驱动）。
 * 不修改原始 MCTS_risk-based-CBF_exp 目录，仅在 work_dir 下生成每轮隔离的
 * patched Run_all.par 与 simfile.sim。需提前运行 G:\Carsim2020\Programs\cslm.exe -min。
 */
class CarSimPlant : public IPlant {
public:
    explicit CarSimPlant(std::string template_dir = "G:/risk/final/experiments/MCTS_risk-based-CBF_exp",
                         bool keep_erd = false);
    ~CarSimPlant() override;

    CarSimPlant(const CarSimPlant &) = delete;
    CarSimPlant &operator=(const CarSimPlant &) = delete;

    const char *name() const override { return "carsim"; }
    double dt() const override { return dt_; }

    bool init(double x0, double y0, double v0_ms, double mu, double stop_time,
              const std::string &work_dir, std::string &err) override;

    bool step(double t_next, const rp_ctrl_output &ctrl,
              rp_ego_state &ego_out, std::string &err) override;

    void close(double t_end) override;

private:
    bool prepare_run_files(double v0_kmh, double mu, double stop_time, std::string &err);
    rp_ego_state parse_exports(const double ex[16]);

    std::string template_dir_;
    std::string work_dir_;
    std::string simfile_path_;
    bool keep_erd_ = false;

    void *dll_ = nullptr;
    double *avz_ptr_ = nullptr;
    double ts_ = 0.0;
    double dt_ = 0.001;
    double cur_t_ = 0.0;
    double x_off_ = 0.0;
    double y_off_ = 0.0;
    double yaw_off_ = 0.0;
    double last_yaw_raw_ = 0.0;
    double yaw_unwrapped_ = 0.0;
    bool has_yaw_ = false;
    bool active_ = false;
};

} // namespace rp_sim
