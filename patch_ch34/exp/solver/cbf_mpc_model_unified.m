function [model, constraint] = cbf_mpc_model_unified(Ts_ctrl)
%CBF_MPC_MODEL_UNIFIED 统一的风险感知 CBF-MPC 模型（一套 acados 求解器覆盖全部对比/消融配置）。
%   模型名仍为 'cbf_mpc_model'，生成的 S-Function 名 acados_solver_sfunction_cbf_mpc_model 不变，
%   Simulink 中 S-Function 块无需改名。
%   车辆动力学与原 CBF_MPCplanning/cbf_mpc_model.m 逐行一致，仅采样周期 Ts 由参数传入（0.025 s）。
%
%   逐 stage 参数 p（16 维）：
%     p(1:12)  [x_i y_i a_i sigma_i] × 3   控制域节点风险包络（compute_ctl_risk_params 计算）
%     p(13)    w_scale   风险代价开关/缩放（0 = 去风险项）
%     p(14)    gamma_cbf 风险感知屏障衰减率 s^-1
%     p(15)    r_thr     归一风险阈值
%     p(16)    gamma_ell 椭圆离散 CBF 每步衰减系数
%   非线性约束 h（6 维）：[alpha_f; alpha_r; cbf_risk; cbf_ell_1; cbf_ell_2; cbf_ell_3]
%   各配置通过 lh 下界启用/禁用（exp_apply_controller_mode），软约束松弛施加于第 3~6 项。

import casadi.*
model = struct(); model.name = 'cbf_mpc_model';
N_obs = 3; state_dimension = 6; Control_dimension = 5;
parameter_dimension = N_obs*4 + 4;
Ts = Ts_ctrl;

%% 车辆参数（同原模型）
Re = 0.325; M = 1430; Lf = 1.05; Lr = 1.61;
Iz = 2059.2; Cf = 72000; Cr = 57662;
Normalize_T = 100; Normalize_u = 0.1;

x_tmp  = SX.sym('SV_tmp', state_dimension + Control_dimension);
u_tmp  = SX.sym('CV_tmp', Control_dimension);
dxdt   = SX.sym('dxdt',   state_dimension + Control_dimension);
CV     = SX.sym('CV',     Control_dimension);
SV     = SX.sym('SV',     state_dimension + Control_dimension);
SV_dot = SX.sym('SV_dot', state_dimension + Control_dimension);
p      = SX.sym('p',      parameter_dimension);

%% 动力学（同原模型）
vx_stable = x_tmp(4) + 0.1;
alphaf = (x_tmp(5) + Lf * x_tmp(6)) / vx_stable - (x_tmp(7) + Ts * u_tmp(1)) * Normalize_u;
alphar = (x_tmp(5) - Lr * x_tmp(6)) / vx_stable;
Fy_F = -2 * Cf * alphaf;  Fy_R = -2 * Cr * alphar;
Fx_fl = (x_tmp(8)  + Ts * u_tmp(2)) * Normalize_T / Re;
Fx_fr = (x_tmp(9)  + Ts * u_tmp(3)) * Normalize_T / Re;
Fx_rl = (x_tmp(10) + Ts * u_tmp(4)) * Normalize_T / Re;
Fx_rr = (x_tmp(11) + Ts * u_tmp(5)) * Normalize_T / Re;
dxdt(1)  = x_tmp(4) * cos(x_tmp(3)) - x_tmp(5) * sin(x_tmp(3));
dxdt(2)  = x_tmp(4) * sin(x_tmp(3)) + x_tmp(5) * cos(x_tmp(3));
dxdt(3)  = x_tmp(6);
dxdt(4)  = (Fx_fl + Fx_fr + Fx_rl + Fx_rr - Fy_F * sin((x_tmp(7) + Ts * u_tmp(1)) * Normalize_u) + M * x_tmp(5) * x_tmp(6)) / M;
dxdt(5)  = (Fy_R + Fy_F * cos((x_tmp(7) + Ts * u_tmp(1)) * Normalize_u) - M * x_tmp(4) * x_tmp(6)) / M;
dxdt(6)  = (Lf * Fy_F - Lr * Fy_R) / Iz;
dxdt(7)  = u_tmp(1); dxdt(8) = u_tmp(2); dxdt(9) = u_tmp(3); dxdt(10) = u_tmp(4); dxdt(11) = u_tmp(5);
F_dxdt = Function('dxdt', {x_tmp, u_tmp}, {dxdt});
expr_f_expl = vertcat(F_dxdt(SV, CV));
expr_f_impl = expr_f_expl - SV_dot;

%% 控制域节点风险（专利式(23)(24)）
zeta_long = 5.0; zeta_lat = 1.2;
risk_raw = 0;
for i = 1:N_obs
    b = 4*(i-1);
    sl = zeta_long * p(b+4); st = zeta_lat * p(b+4);
    risk_raw = risk_raw + p(b+3) * exp(-((SV(1)-p(b+1))^2/(2*sl^2) + (SV(2)-p(b+2))^2/(2*st^2)));
end
risk_raw = 0.5 * (risk_raw + 1e4 - abs(risk_raw - 1e4));
risk_raw = 0.5 * (risk_raw + abs(risk_raw));
model.risk = p(13) * risk_raw;                % 代价输出（w_scale = 0 时去风险项）
risk_norm = risk_raw / (1 + risk_raw);

%% 风险感知梯度屏障（专利式(25)(26)）
grad_r = gradient(risk_norm, vertcat(SV(1), SV(2)));
v_wx = SV(4) * cos(SV(3)) - SV(5) * sin(SV(3));
v_wy = SV(4) * sin(SV(3)) + SV(5) * cos(SV(3));
h_barrier = p(15) - risk_norm;
cbf_risk = -(grad_r(1) * v_wx + grad_r(2) * v_wy) + p(14) * h_barrier;

%% 基础椭圆离散 CBF（原 cbf_mpc_model_basic.m，作为对比基线）
radius = 1.5; obs_h = 4; obs_w = 2;
Xn = SV(1) + Ts * v_wx; Yn = SV(2) + Ts * v_wy;
cbf_ell = SX.zeros(N_obs, 1);
for i = 1:N_obs
    b = 4*(i-1);
    Hc = sqrt(((SV(1)-p(b+1))/obs_h)^2 + ((SV(2)-p(b+2))/obs_w)^2 + 1e-9) - radius;
    Hn = sqrt(((Xn   -p(b+1))/obs_h)^2 + ((Yn   -p(b+2))/obs_w)^2 + 1e-9) - radius;
    cbf_ell(i) = Hn - (1 - p(16)) * Hc;
end

%% 侧偏角约束（同原模型）
vx_s = SV(4) + 0.1;
alpha_f = (SV(5) + Lf * SV(6)) / vx_s - (SV(7) + Ts * CV(1)) * Normalize_u;
alpha_r = (SV(5) - Lr * SV(6)) / vx_s;

constraint = struct();
constraint.expr = vertcat(alpha_f, alpha_r, cbf_risk, cbf_ell);
constraint.nh = 6;
constraint.idx_soft = 3:6;

model.nx = state_dimension + Control_dimension; model.nu = Control_dimension; model.np = parameter_dimension;
model.sym_x = SV; model.sym_xdot = SV_dot; model.sym_u = CV; model.sym_p = p;
model.expr_f_expl = expr_f_expl; model.expr_f_impl = expr_f_impl;
end
