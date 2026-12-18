"""Ch5 架构 4 验证：验证 Python 通过 risk_planner.dll (ctypes) 进行神经网络外接预测闭环控制。"""

import ctypes
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python"))

import risk_planner as rp


def check_shaped_collision(lib, dll_path):
    # Place a stationary obstacle at sample 22 of the nominal smoothed curve.
    # Small fixture footprints let the integrated CR sequence clear the object,
    # while the smoothed version of the same sequence passes through its center.
    cfg = rp.RpConfig()
    lib.rp_default_config(ctypes.byref(cfg))
    cfg.seed = 3
    cfg.prediction_mode = rp.RP_PRED_EXTERNAL
    cfg.mcts.w_speed = 40.0  # This seed and weight reproduce the nominal six-stage CR curve.
    cfg.mcts.use_risk = 0
    cfg.mcts.use_lane = 0  # Isolate the shaping collision check on that same curve.
    cfg.mcts.col_s, cfg.mcts.col_d = 0.5, 0.15
    cfg.veh.length, cfg.veh.width = 0.4, 0.1
    obstacle_length, obstacle_width = 0.6, 0.2
    ego = [0.0, cfg.lane_width, 0.0, cfg.v_des, 0.0, 0.0]
    with rp.RiskPlanner(cfg, dll_path=dll_path) as planner:
        st, clear, _, _ = planner.step(0.0, ego, [], with_mpc=False)
        assert st == rp.RP_OK and clear.n == 61
        assert list(clear.actions[:clear.n_actions]) == [7] * 6  # CR from the left lane
        px, py = clear.plan[22].x, clear.plan[22].y
        planner.reset()
        st, avoid, _, _ = planner.step(
            0.0, ego, [(px, py, 0.0, 0.0, 0.0, obstacle_length, obstacle_width)],
            preds=[[(px, py)] * 61], with_mpc=False)
        assert st == rp.RP_OK and avoid.n == clear.n
        assert list(avoid.actions[:avoid.n_actions]) == list(clear.actions[:clear.n_actions])
        # Same action sequence, but the obstacle contains the nominal sample.
        # Verify the published first step is the raw CR bicycle integration.
        dy = -cfg.lane_width
        alpha = math.atan2(dy, math.sqrt(cfg.mcts.preview ** 2 - dy ** 2))
        wheelbase = cfg.veh.lf + cfg.veh.lr
        steer = math.atan2(2 * wheelbase * math.sin(alpha), cfg.mcts.preview)
        beta = math.atan(cfg.veh.lr / wheelbase * math.tan(steer))
        ds = cfg.v_des * cfg.plan.dt
        assert math.isclose(avoid.plan[1].x, ds * math.cos(beta), abs_tol=1e-9)
        assert math.isclose(avoid.plan[1].y, ego[1] + ds * math.sin(beta), abs_tol=1e-9)
        for point in avoid.plan[:avoid.n]:
            c, s = math.cos(point.yaw), math.sin(point.yaw)
            dx, dy = px - point.x, py - point.y
            # Independent projections onto both vehicle axes and both obstacle axes.
            assert any(abs(dx*nx + dy*ny) >
                       (cfg.veh.length*abs(c*nx + s*ny) + cfg.veh.width*abs(-s*nx + c*ny) +
                        obstacle_length*abs(nx) + obstacle_width*abs(ny)) / 2
                       for nx, ny in ((1., 0.), (0., 1.), (c, s), (-s, c)))



def main() -> int:
    dll_path = sys.argv[1] if len(sys.argv) > 1 else None
    lib = rp.load_library(dll_path)
    print("Loaded DLL:", lib.rp_build_info().decode("utf-8"), "ABI:", lib.rp_abi_version())
    if hasattr(lib, "rp_controller_road_comfort_weight"):
        weight = lib.rp_controller_road_comfort_weight()
        assert math.isfinite(weight) and weight >= 0.0
        assert (weight > 0) == bool(lib.rp_controller_has_road_comfort_band())

    check_shaped_collision(lib, dll_path)

    # An empty road at the target speed and reference offset admits zero-cost CK.
    cfg_clear = rp.RpConfig()
    lib.rp_default_config(ctypes.byref(cfg_clear))
    cfg_clear.seed = 4
    cfg_clear.prediction_mode = rp.RP_PRED_EXTERNAL
    with rp.RiskPlanner(cfg_clear, dll_path=dll_path) as planner:
        ego = [0.0, 0.0, 0.0, cfg_clear.v_des, 0.0, 0.0]
        st, plan, _, _ = planner.step(0.0, ego, [], with_mpc=False)
        assert st == rp.RP_OK and plan.n == 61 and plan.n_actions == 6
        chosen = list(plan.actions[:plan.n_actions])
        assert chosen == [1] * 6
        assert all(math.isclose(p.v, cfg_clear.v_des, abs_tol=1e-9) for p in plan.plan[:plan.n])
        planner.reset()
        st, repeat, _, _ = planner.step(0.0, ego, [], with_mpc=False)
        assert st == rp.RP_OK and repeat.n == plan.n
        assert list(repeat.actions[:repeat.n_actions]) == chosen
        assert [(p.x, p.y, p.yaw, p.v) for p in repeat.plan[:repeat.n]] == [
            (p.x, p.y, p.yaw, p.v) for p in plan.plan[:plan.n]]

    cfg = rp.RpConfig()
    lib.rp_default_config(ctypes.byref(cfg))
    cfg.planner_mode = rp.RP_PLANNER_MCTS
    cfg.prediction_mode = rp.RP_PRED_EXTERNAL
    cfg.controller_mask = rp.RP_CTRL_TRACKING | rp.RP_CTRL_CBF
    cfg.v_des = 60.0 / 3.6

    # 模拟第 5 章神经网络多智能体场景：前车同向缓行，右侧并行，自车应规划并跟踪换道避让
    traj1 = []
    with rp.RiskPlanner(cfg, dll_path=dll_path) as planner:
        ego = [0.0, 0.0, 0.0, 60.0 / 3.6, 0.0, 0.0]
        for k in range(round(1.0 / cfg.mpc.Ts)):
            t = cfg.mpc.Ts * k
            ag0_x = 22.0 + 3.0 * t
            ag1_x = 18.0 + 6.0 * t
            agents = [
                (ag0_x, 0.0, 0.0, 3.0, 0.0, 5.27, 1.95),
                (ag1_x, -3.5, 0.0, 6.0, 0.0, 5.09, 1.88),
            ]
            # 外部“神经网络”预测张量（61 x 2）
            p0 = [(ag0_x + 3.0 * (j + 1) * 0.05, 0.0) for j in range(61)]
            p1 = [(ag1_x + 6.0 * (j + 1) * 0.05, -3.5) for j in range(61)]
            st, plan, ctrl, diag = planner.step(t, ego, agents, preds=[p0, p1], pred_dt=0.05)
            assert st in (rp.RP_OK, rp.RP_ERR_SOLVER), f"unexpected status {st}"
            assert ctrl is not None and ctrl.n == 5
            assert all(math.isfinite(ctrl.u[i]) for i in range(5))
            if k == 0:
                assert plan.n == 61 and plan.plan[60].y > 1.0, f"expected left lane change, got {plan.plan[60].y}"
            traj1.append((ctrl.x_next[0], ctrl.x_next[1], ctrl.u[0]))
            ego = list(ctrl.x_next[:6])

        # 验证 reset 可重复性
        planner.reset()
        p1_buf, p2_buf = planner.get_last_prediction()
        assert len(p1_buf) == 51 * 6 and len(p2_buf) == 61 * 6

    # 验证内置 LSTM 模式通过 DLL 正常运行 10 步
    cfg_lstm = rp.RpConfig()
    lib.rp_default_config(ctypes.byref(cfg_lstm))
    cfg_lstm.planner_mode = rp.RP_PLANNER_DP
    cfg_lstm.prediction_mode = rp.RP_PRED_LSTM
    with rp.RiskPlanner(cfg_lstm, dll_path=dll_path) as planner:
        ego = [0.0, 0.0, 0.0, 60.0 / 3.6, 0.0, 0.0]
        for k in range(10):
            t = cfg_lstm.mpc.Ts * k
            ag0 = (35.0 + 12.0 * t, 0.0, 0.0, 12.0, 0.0, 5.27, 1.95)
            st, plan, ctrl, diag = planner.step(t, ego, [ag0])
            assert st in (rp.RP_OK, rp.RP_ERR_SOLVER)
            ego = list(ctrl.x_next[:6])

    print(f"Python DLL test PASSED: final ego=({traj1[-1][0]:.2f}, {traj1[-1][1]:.2f}), {len(traj1)} external-pred + 10 LSTM steps OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
