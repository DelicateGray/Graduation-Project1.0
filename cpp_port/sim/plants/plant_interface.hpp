#pragma once

#include "risk_planner_api.h"
#include <string>

namespace rp_sim {

/* 被控车动力学后端抽象接口（支持 CarSim C API 主后端与 Bicycle 物理回退后端）。 */
class IPlant {
public:
    virtual ~IPlant() = default;

    virtual const char *name() const = 0;
    virtual double dt() const = 0;

    virtual bool init(double x0, double y0, double v0_ms, double mu, double stop_time,
                      const std::string &work_dir, std::string &err) = 0;

    /* 保持当前控制输入 ctrl 至时刻 t_next，输出最新自车状态 */
    virtual bool step(double t_next, const rp_ctrl_output &ctrl,
                      rp_ego_state &ego_out, std::string &err) = 0;

    virtual void close(double t_end) = 0;
};

} // namespace rp_sim
