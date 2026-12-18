function [model, constraint] = cbf_mpc_model()
% =========================================================================
% EDRF + 连续时间 CBF（per-stage 参数，逐步 3 Gauss 叠加）
%
% 参数 p (np = N_obs*4 = 12，逐 stage 变化):
%   [x₁,y₁,a_s₁,σ₁, x₂,y₂,a_s₂,σ₂, x₃,y₃,a_s₃,σ₃]
%
%   a_s, σ_s 由外部 compute_edrf_params 根据完整轨迹预计算:
%     s(t)     = 累计路径长度
%     s_total  = 轨迹总长
%     a_s(t)   = q * (s(t) - s_total)²
%     σ_s(t)   = (b + k·K) * s(t) + c
%
% EDRF 风险场（每步叠加 N_obs 个 Gauss）:
%   risk(x,y) = Σ_i a_s_i * exp( -||(x,y)-(x_i,y_i)||² / (2σ_i²) )
%
% CBF 约束: ḣ + γ·h ≥ 0
%   h = risk_threshold - risk_norm - α·(∇risk_norm · v_world)
% =========================================================================

import casadi.*
model      = struct();
model.name = 'cbf_mpc_model';

global Ts N_obs;

%% ---- 编译时常量 ----
state_dimension   = 6;
Control_dimension = 5;

if isempty(N_obs), N_obs = 3; end

parameter_dimension = N_obs * 4;    % 每车 [x, y, a_s, σ_s]

%% ---- 车辆参数 ----
Re = 0.325;     M  = 1430;     Lf = 1.05;     Lr  = 1.61;
Iz = 2059.2;    Cf = 72000;    Cr = 57662;    dr  = 1.55;
Iw = 22.5;

Normalize_T = 100;
Normalize_u = 0.1;
Ts          = 0.05;

%% ---- CasADi SX 符号 ----
x_tmp  = SX.sym('SV_tmp', state_dimension + Control_dimension);
u_tmp  = SX.sym('CV_tmp', Control_dimension);
dxdt   = SX.sym('dxdt',   state_dimension + Control_dimension);
CV     = SX.sym('CV',     Control_dimension);
SV     = SX.sym('SV',     state_dimension + Control_dimension);
SV_dot = SX.sym('SV_dot', state_dimension + Control_dimension);
p      = SX.sym('p',      parameter_dimension);

%% ---- 车辆动力学 ----
% 使用带微小正则项的分母，防止低速/静止状态下除以 0 产生 NaN 导致求解器崩溃
vx_stable = x_tmp(4) + 0.1;
alphaf = (x_tmp(5) + Lf * x_tmp(6)) / vx_stable - (x_tmp(7) + Ts * u_tmp(1)) * Normalize_u;
alphar = (x_tmp(5) - Lr * x_tmp(6)) / vx_stable;

Fy_F = -2 * Cf * alphaf;
Fy_R = -2 * Cr * alphar;

Fx_fl = (x_tmp(8)  + Ts * u_tmp(2))  * Normalize_T / Re;
Fx_fr = (x_tmp(9)  + Ts * u_tmp(3))  * Normalize_T / Re;
Fx_rl = (x_tmp(10) + Ts * u_tmp(4))  * Normalize_T / Re;
Fx_rr = (x_tmp(11) + Ts * u_tmp(5))  * Normalize_T / Re;

dxdt(1)  = x_tmp(4) * cos(x_tmp(3)) - x_tmp(5) * sin(x_tmp(3));
dxdt(2)  = x_tmp(4) * sin(x_tmp(3)) + x_tmp(5) * cos(x_tmp(3));
dxdt(3)  = x_tmp(6);
dxdt(4)  = (Fx_fl + Fx_fr + Fx_rl + Fx_rr ...
            - Fy_F * sin((x_tmp(7) + Ts * u_tmp(1)) * Normalize_u) ...
            + M * x_tmp(5) * x_tmp(6)) / M;
dxdt(5)  = (Fy_R + Fy_F * cos((x_tmp(7) + Ts * u_tmp(1)) * Normalize_u) ...
            - M * x_tmp(4) * x_tmp(6)) / M;
dxdt(6)  = (Lf * Fy_F - Lr * Fy_R) / Iz;
dxdt(7)  = u_tmp(1);
dxdt(8)  = u_tmp(2);
dxdt(9)  = u_tmp(3);
dxdt(10) = u_tmp(4);
dxdt(11) = u_tmp(5);

F_dxdt      = Function('dxdt', {x_tmp, u_tmp}, {dxdt});
expr_f_expl = vertcat(F_dxdt(SV, CV));
expr_f_impl = expr_f_expl - SV_dot;

%% =====================================================================
%  EDRF 风险场（per-stage N_obs 个 Gauss 叠加）
% =====================================================================
risk_raw = 0;
for i = 1:N_obs
    idx     = 4 * (i - 1);
    x_obs   = p(idx + 1);
    y_obs   = p(idx + 2);
    a_s_i   = p(idx + 3);
    sigma_i = p(idx + 4);

    dx2 = (SV(1) - x_obs)^2;
    dy2 = (SV(2) - y_obs)^2;

    sigma_long = 5.0 * sigma_i;     % 纵向覆盖增加至 5.0σ，约 37.5m 覆盖范围，为 MPC 提供超长的纵向危险感知"尾翼”以实现提前换道
    sigma_lat  = 1.2 * sigma_i;     % 横向覆盖 ~3σ ≈ 4.5m (min)
    risk_raw = risk_raw + a_s_i * exp( -(dx2/(2*sigma_long^2) + dy2/(2*sigma_lat^2)) );
end

risk_raw = 0.5 * (risk_raw + 1e4 - abs(risk_raw - 1e4));   % min(raw, 1e4)
risk_raw = 0.5 * (risk_raw + abs(risk_raw));                % max(raw, 0)

model.risk = risk_raw;

%% =====================================================================
%  归一化 + CBF 参数
% =====================================================================
risk_norm = risk_raw / (1 + risk_raw);

risk_threshold = 0.20;      % 安全裕度
gamma_cbf      = 0.25;     % CBF 衰减率降低至 0.25，放缓接近危险区域的允许速率，强迫系统提前进行换道调整

%% =====================================================================
%  连续时间 CBF — 简单屏障（单次梯度，无方向歧义）
%
%  h      = risk_threshold - risk_norm           (只依赖位置)
%  ḣ      = -∇(risk_norm) · v_world              (单次 CasADi 梯度)
%  CBF:   ḣ + γ·h ≥ 0
%         → -∇risk·v_world + γ·(threshold - risk) ≥ 0
%
%  含义: "当 risk 趋向 threshold 时，禁止继续驶向更危险的方向"
%  与梯度耦合 h 的区别: h 不含速度，不会偏袒倒车
%  与离散 CBF 的区别: 能看到当前速度方向，提前约束
% =====================================================================
grad_r = gradient(risk_norm, vertcat(SV(1), SV(2)));

v_wx = SV(4) * cos(SV(3)) - SV(5) * sin(SV(3));
v_wy = SV(4) * sin(SV(3)) + SV(5) * cos(SV(3));

h_barrier = risk_threshold - risk_norm;            % 简单屏障，无梯度耦合
h_dot     = -(grad_r(1) * v_wx + grad_r(2) * v_wy); % -d(risk)/dt

cbf_constraint = h_dot + gamma_cbf * h_barrier;

%% ---- 侧偏角约束 ----
% 使用带微小正则项的分母，防止低速/静止状态下除以 0 产生 NaN 导致求解器崩溃
vx_stable_cbf = SV(4) + 0.1;
alpha_f = (SV(5) + Lf * SV(6)) / vx_stable_cbf - (SV(7) + Ts * CV(1)) * Normalize_u;
alpha_r = (SV(5) - Lr * SV(6)) / vx_stable_cbf;

constraint.alpha_f = Function('alpha_f', {SV, CV}, {alpha_f});
constraint.alpha_r = Function('alpha_r', {SV, CV}, {alpha_r});

constraint.alpha_f_min = -0.12;
constraint.alpha_f_max =  0.12;
constraint.alpha_r_min = -0.12;
constraint.alpha_r_max =  0.12;

%% ---- 约束汇总 ----
constraint.cbf     = Function('cbf', {SV, CV, p}, {cbf_constraint});
constraint.cbf_min = 0;
constraint.cbf_max = 1e15;

constraint.expr = vertcat(alpha_f, alpha_r, cbf_constraint);

%% ---- 模型输出 ----
model.nx       = state_dimension + Control_dimension;
model.nu       = Control_dimension;
model.np       = parameter_dimension;
model.sym_x    = SV;
model.sym_xdot = SV_dot;
model.sym_u    = CV;
model.sym_p    = p;
model.expr_f_expl = expr_f_expl;
model.expr_f_impl = expr_f_impl;

end
