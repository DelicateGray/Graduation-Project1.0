%EXP_INIT_WORKSPACE 基础工作区初始化脚本（由 exp_run_one 通过 evalin('base',...) 调用）。
%   替代原 init_edrf_mpc：时域改为 25 ms × 50；约束边界向量供 Simulink Constant 块使用。
global Predictive_Horizon Control_Horizon Ts N_obs
Predictive_Horizon = 50;
Control_Horizon = Predictive_Horizon;
Ts = 0.025;
N_obs = 3;
% 注意：不在此处改 pind（模型中可能以 Data Store / Simulink.Signal 定义），复位方式见指令文档 §5.1 第 6 条
lbx = [-1e5, -6, -1e5, -1e5, -1e5, -1e5, -7, -3.05, -3.05, -3.05, -3.05];
ubx = -lbx;
lbu = [-7, -5, -5, -5, -5];
ubu = -lbu;
TrajectoryGenerator;                       % 生成 Reference、x_ref_func 等（会把 Predictive_Horizon 设为 50）
Ts = 0.025;
