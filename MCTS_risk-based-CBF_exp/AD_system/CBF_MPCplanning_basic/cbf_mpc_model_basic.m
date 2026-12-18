function [model, constraint] = cbf_mpc_model_basic()
% =========================================================================
% 基本 CBF-MPC 模型（对比实验用）
%
% 参照 planning/pathtracking_model.m 中的 CBF 设计:
%   - 使用椭圆屏障函数 (考虑车辆纵横尺寸差异):
%       h_i = sqrt((dx/obs_height)^2 + (dy/obs_width)^2) - radius
%   - 离散时间 CBF 约束:
%       H_next - (1 - CBF_coefficient) * H_current >= 0
%   - 无风险场, model.risk = 0
%
% 参数 p (np = N_obs*4 = 12，逐 stage 变化，与原版接口一致):
%   [x₁,y₁,a_s₁,σ₁, x₂,y₂,a_s₂,σ₂, x₃,y₃,a_s₃,σ₃]
%   注意: 仅使用每车的前两维 (x, y)，后两维 (a_s, σ_s) 不使用
%
% 车辆动力学与原版完全一致，未做任何修改。
% =========================================================================

import casadi.*
model      = struct();
model.name = 'cbf_mpc_basic_model';

global Ts N_obs;

%% ---- 编译时常量 ----
state_dimension   = 6;
Control_dimension = 5;

if isempty(N_obs), N_obs = 3; end

parameter_dimension = N_obs * 4;    % 每车 [x, y, a_s, σ_s]，与原版接口一致，仅使用前两维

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

%% ---- 车辆动力学 (与原版完全一致) ----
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
%  基本 CBF — 椭圆屏障函数 + 离散时间 CBF（参照 planning/pathtracking_model.m）
%
%  椭圆屏障函数 (考虑车辆纵横尺寸差异):
%    H = sqrt( (dx/obs_height)^2 + (dy/obs_width)^2 ) - radius
%      obs_height = 4  (纵向半轴，对应车长方向)
%      obs_width  = 2  (横向半轴，对应车宽方向)
%      radius     = 1.5 (安全裕度)
%
%  离散时间 CBF 约束:
%    H_next - (1 - CBF_coefficient) * H_current >= 0
%      CBF_coefficient = 0.4
%
%  其中:
%    X_next = X + Ts * (vx*cos(yaw) - vy*sin(yaw))
%    Y_next = Y + Ts * (vx*sin(yaw) + vy*cos(yaw))
% =====================================================================

%% ---- CBF 参数 ----
radius          = 1.5;      % 安全裕度
obs_height      = 4;        % 纵向半轴 (车长方向)
obs_width       = 2;        % 横向半轴 (车宽方向)
CBF_coefficient = 0.4;      % CBF 衰减系数

%% ---- 自车当前 / 下一步位置 ----
X = SV(1);
Y = SV(2);

X_next = X + Ts * (SV(4) * cos(SV(3)) - SV(5) * sin(SV(3)));
Y_next = Y + Ts * (SV(4) * sin(SV(3)) + SV(5) * cos(SV(3)));

%% ---- 逐障碍物构建 CBF 约束 ----
cbf_constraints = SX.sym('cbf_vec', N_obs);
for i = 1:N_obs
    idx     = 4 * (i - 1);       % 每车占 4 维，仅取前两维
    X_obs   = p(idx + 1);
    Y_obs   = p(idx + 2);

    % 当前步椭圆屏障函数
    H_current = sqrt(((X - X_obs) / obs_height)^2 + ((Y - Y_obs) / obs_width)^2) - radius;

    % 下一步椭圆屏障函数
    H_next    = sqrt(((X_next - X_obs) / obs_height)^2 + ((Y_next - Y_obs) / obs_width)^2) - radius;

    % 离散时间 CBF 约束: H_next - (1 - gamma) * H_current >= 0
    cbf_constraints(i) = H_next - (1 - CBF_coefficient) * H_current;
end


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
% 逐障碍物 CBF Function 句柄
for i = 1:N_obs
    constraint.(['cbf_' num2str(i)]) = Function(['cbf_' num2str(i)], {SV, CV, p}, {cbf_constraints(i)});
end
constraint.cbf_min = 0;
constraint.cbf_max = 1e15;

% 非线性约束表达式: [alpha_f; alpha_r; cbf_1; cbf_2; ...; cbf_N_obs]
constraint.expr = vertcat(alpha_f, alpha_r, cbf_constraints);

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
