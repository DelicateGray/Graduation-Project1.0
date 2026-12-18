function [model, constraint] = cbf_mpc_model_unified(Ts_ctrl, N_obs, footprint, yaw_kernel, predictive_barrier, local_radius)
%CBF_MPC_MODEL_UNIFIED 统一的风险感知 CBF-MPC 模型（一套 acados 求解器覆盖全部对比/消融配置）。
%   模型名仍为 'cbf_mpc_model'，生成的 S-Function 名 acados_solver_sfunction_cbf_mpc_model 不变，
%   Simulink 中 S-Function 块无需改名。
%   车辆动力学与原 CBF_MPCplanning/cbf_mpc_model.m 一致，执行器和屏障按传入的 Ts_ctrl 离散化。
%
%   每个预测节点的参数 p 依次为：
%     各周车的 [x_i y_i a_i sigma_i]，共 4*N_obs 项；
%     历史风险代价缩放 w_scale（footprint 布局仅保留槽位）、屏障衰减率 gamma_cbf、
%     归一风险阈值 r_thr、椭圆衰减系数 gamma_ell；
%     启用 footprint 时追加道路法向、偏置及自车半长、半宽，共 5 项；
%     启用 yaw_kernel 时追加 N_obs 个周车航向（世界坐标系，rad），再追加横向支撑半宽（m）。
%     半宽为 0 时沿用高斯消融，紧支撑实验要求 1 m < 半宽 < 车道宽度。
%     可选预测屏障再追加模式位及每车 8 项 [nx,ny,x,y,vx,vy,投影半径,预瞄秒数]。
%     可选局部半径布局在共享半宽后追加各周车的半径增量（m），每个节点独立传入。
%   h 含前后轮侧偏、风险 CBF、各周车的椭圆 CBF；footprint 另加四个角点边界。

import casadi.*
model = struct(); model.name = 'cbf_mpc_model';
if nargin < 2, N_obs = 3; end
if nargin < 3, footprint = false; end
if nargin < 4, yaw_kernel = false; end
if nargin < 5, predictive_barrier = false; end
if nargin < 6, local_radius = false; end
assert(~predictive_barrier || (footprint && yaw_kernel && N_obs == 5));
assert(~local_radius || (footprint && yaw_kernel && N_obs == 5 && ~predictive_barrier));
state_dimension = 6; Control_dimension = 5;
settings = 4*N_obs;
% Optional obstacle headings in radians follow the existing settings/road geometry.
yaw_offset = settings + 4 + 5*double(footprint);
legacy_dimension = yaw_offset + (N_obs + 1)*double(yaw_kernel);
parameter_dimension = legacy_dimension + (1 + 8*N_obs)*double(predictive_barrier) + N_obs*double(local_radius);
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
if yaw_kernel
    lane_half = p(legacy_dimension);
    compact = lane_half > 0;
end
risk_raw = 0;
for i = 1:N_obs
    b = 4*(i-1);
    sl = zeta_long * p(b+4); st = zeta_lat * p(b+4);
    dx = SV(1)-p(b+1); dy = SV(2)-p(b+2);
    if yaw_kernel
        phi = p(yaw_offset+i);
        dl = cos(phi)*dx + sin(phi)*dy;
        dt = -sin(phi)*dx + cos(phi)*dy;
    else
        dl = dx; dt = dy;
    end
    kernel = exp(-(dl^2/(2*sl^2) + dt^2/(2*st^2)));
    if yaw_kernel
        radius_i = lane_half;
        if local_radius
            radius_i = radius_i + p(legacy_dimension+i);
        end
        % Keep the Gaussian ablation finite when the shared radius is zero.
        support_radius = if_else(compact, radius_i, 1);
        lateral = fmax(0, 1 - (dt/support_radius)^2)^3;
        kernel = if_else(compact, lateral*exp(-dl^2/(2*sl^2)), kernel);
    end
    risk_raw = risk_raw + p(b+3) * kernel;
end
risk_raw = 0.5 * (risk_raw + 1e4 - abs(risk_raw - 1e4));
risk_raw = 0.5 * (risk_raw + abs(risk_raw));
if ~footprint
    model.risk = p(settings+1) * risk_raw;
end
risk_norm = risk_raw / (1 + risk_raw);

%% 风险感知梯度屏障（专利式(25)(26)）
grad_r = gradient(risk_norm, vertcat(SV(1), SV(2)));
v_wx = SV(4) * cos(SV(3)) - SV(5) * sin(SV(3));
v_wy = SV(4) * sin(SV(3)) + SV(5) * cos(SV(3));
h_barrier = p(settings+3) - risk_norm;
cbf_risk = -(grad_r(1) * v_wx + grad_r(2) * v_wy) + p(settings+2) * h_barrier;

%% 基础椭圆离散 CBF（原 cbf_mpc_model_basic.m，作为对比基线）
radius = 1.5; obs_h = 4; obs_w = 2;
Xn = SV(1) + Ts * v_wx; Yn = SV(2) + Ts * v_wy;
cbf_ell = SX.zeros(N_obs, 1);
for i = 1:N_obs
    b = 4*(i-1);
    Hc = sqrt(((SV(1)-p(b+1))/obs_h)^2 + ((SV(2)-p(b+2))/obs_w)^2 + 1e-9) - radius;
    Hn = sqrt(((Xn   -p(b+1))/obs_h)^2 + ((Yn   -p(b+2))/obs_w)^2 + 1e-9) - radius;
    cbf_ell(i) = Hn - (1 - p(settings+4)) * Hc;
end

% On this opt-in ABI the candidate reuses the five independently softened
% ellipse rows. Mode zero reproduces the existing ellipse and risk rows.
if predictive_barrier
    enabled = p(legacy_dimension + 1) > 0;
    next = SV + Ts * expr_f_expl;
    ego_size = p(settings+8:settings+9);  % half length and half width
    for i = 1:N_obs
        first = legacy_dimension + 2 + 8*(i-1);
        witness = p(first:first+7);
        normal = witness(1:2);
        obstacle_velocity = witness(5:6);
        Hc = preview_clearance(SV, ego_size, witness, witness(3:4));
        Hn = preview_clearance(next, ego_size, witness, witness(3:4) + Ts*obstacle_velocity);
        % Rates are in m/s, with the same 1/s decay as the legacy risk CBF.
        rate = (Hn - Hc)/Ts + p(settings+2)*Hc;
        cbf_ell(i) = if_else(enabled, if_else(dot(normal,normal) > 0.5, rate, 1), cbf_ell(i));
    end
end

%% 侧偏角约束（同原模型）
vx_s = SV(4) + 0.1;
alpha_f = (SV(5) + Lf * SV(6)) / vx_s - (SV(7) + Ts * CV(1)) * Normalize_u;
alpha_r = (SV(5) - Lr * SV(6)) / vx_s;

constraint = struct();
constraint.expr = vertcat(alpha_f, alpha_r, cbf_risk, cbf_ell);
constraint.nh = 3 + N_obs;
constraint.idx_soft = 3:constraint.nh;
if footprint
    % All four corners have hard signed-distance bounds, even at the terminal stage.
    % Stage parameters: unit road normal, normal offset, half length, half width.
    geom = p(settings+5:settings+9);
    lateral = geom(1)*SV(1) + geom(2)*SV(2) - geom(3);
    % Squaring the signed excess gives the minimum quadratic penalty on the
    % two nonnegative slacks for -4 <= lateral <= 4, in road-normal metres.
    model.center_band_half_width_m = 4;
    model.center_band_excess = fmax(lateral-model.center_band_half_width_m, 0) ...
        + fmin(lateral+model.center_band_half_width_m, 0);
    along = geom(4)*(geom(1)*cos(SV(3)) + geom(2)*sin(SV(3)));
    across = geom(5)*(-geom(1)*sin(SV(3)) + geom(2)*cos(SV(3)));
    constraint.corners = vertcat(lateral+along+across, lateral+along-across, ...
                                 lateral-along+across, lateral-along-across);
    constraint.expr = vertcat(constraint.expr, constraint.corners);
    constraint.nh = constraint.nh + 4;
end

model.nx = state_dimension + Control_dimension; model.nu = Control_dimension; model.np = parameter_dimension;
model.sym_x = SV; model.sym_xdot = SV_dot; model.sym_u = CV; model.sym_p = p;
model.expr_f_expl = expr_f_expl; model.expr_f_impl = expr_f_impl;
end

function h = preview_clearance(x, ego_size, witness, obstacle)
% The selected unit axis points from the predicted obstacle towards the
% reference ego. Freeze it for this local step, then evaluate the actual
% optimization state on that plane, including candidate yaw and velocity.
import casadi.*
n = witness(1:2);
e = [cos(x(3)); sin(x(3))];
f = [-e(2); e(1)];
world_velocity = e*x(4) + f*x(5);
support = ego_size(1)*sqrt(dot(n,e)^2 + 1e-12) ...
        + ego_size(2)*sqrt(dot(n,f)^2 + 1e-12);
closing = fmax(0, dot(n, witness(5:6) - world_velocity));
clearance_margin = 1.5;  % m
brake_deceleration = 4;  % m/s^2, assumed closing-speed reduction on this axis
h = dot(n, x(1:2) + witness(8)*world_velocity - obstacle) ...
    - support - witness(7) - clearance_margin - closing^2/(2*brake_deceleration);
end
