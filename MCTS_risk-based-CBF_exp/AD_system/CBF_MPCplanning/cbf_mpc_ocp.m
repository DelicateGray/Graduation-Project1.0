% =========================================================================
% CBF-MPC OCP 配置脚本 (acados)
%
% 【脚本模式】— 与原 planning/pathtracking_ocp.m 一致
%   直接运行此脚本，所有变量（ocp, lbh, ubh, ocp_model, ocp_opts 等）
%   进入当前 workspace，便于调试和 Simulink 集成。
%
% 运行后 workspace 中出现:
%   ocp          — acados solver 对象，用于 ocp.set() / ocp.solve()
%   lbh, ubh     — 非线性约束边界值 (1×3 double)
%   ocp_model    — acados model 对象
%   ocp_opts     — acados solver 配置
%
% 非线性约束: [alpha_f; alpha_r; cbf]  (lbh/ubh 按此顺序)
% =========================================================================

import casadi.*

global Predictive_Horizon Control_Horizon Ts N_obs;

Predictive_Horizon = 50;
Control_Horizon    = 50;

if isempty(N_obs)
    N_obs = 3;
end

%% Solver 配置
compile_interface       = 'auto';
codgen_model            = 'true';
nlp_solver              = 'sqp_rti';
qp_solver               = 'partial_condensing_hpipm';
nlp_solver_exact_hessian = 'false';
qp_solver_cond_N        = 5;
regularize_method       = 'no_regularize';
sim_method              = 'irk';

%% 加载模型
[model, constraint] = cbf_mpc_model();

N  = Predictive_Horizon;
T  = Predictive_Horizon * Ts;

nx  = model.nx;
nu  = model.nu;
np  = model.np;
ny  = nx + nu + 1;      % [x(11); u(5); risk(1)]
ny_e = nx;

%% 构建 acados OCP Model
ocp_model = acados_ocp_model();
ocp_model.set('name', model.name);
ocp_model.set('T', T);

ocp_model.set('sym_x',    model.sym_x);
ocp_model.set('sym_u',    model.sym_u);
ocp_model.set('sym_p',    model.sym_p);
ocp_model.set('sym_xdot', model.sym_xdot);

%% 动力学
if strcmp(sim_method, 'erk')
    ocp_model.set('dyn_type', 'explicit');
    ocp_model.set('dyn_expr_f', model.expr_f_expl);
else
    ocp_model.set('dyn_type', 'implicit');
    ocp_model.set('dyn_expr_f', model.expr_f_impl);
end

%% 代价函数（非线性最小二乘）
weight_X       = 1;
weight_Y       = 30;
weight_YAW     = 1;
weight_Vx      = 1;
weight_Du      = 50;
weight_DT      = 1;
weight_track   = 40;
weight_smooth  = 50;
weight_risk    = 100;

cost_type = 'nonlinear_ls';

y_expr   = vertcat(model.sym_x, model.sym_u, model.risk);
y_expr_e = vertcat(model.sym_x);

Q   = diag([weight_X, weight_Y, weight_YAW, weight_Vx, 0, 0, 0, 0, 0, 0, 0]);
R   = eye(nu);
R(1,1) = weight_Du;
R(2,2) = weight_DT;
R(3,3) = weight_DT;
R(4,4) = weight_DT;
R(5,5) = weight_DT;
Qe  = diag([weight_X, weight_Y, weight_YAW, weight_Vx, 0, 0, 0, 0, 0, 0, 0]);

ocp_model.set('cost_type',    cost_type);
ocp_model.set('cost_type_e',  cost_type);
ocp_model.set('cost_expr_y',    y_expr);
ocp_model.set('cost_expr_y_e',  y_expr_e);

W   = blkdiag(weight_track .* Q, weight_smooth .* R, weight_risk);
W_e = Qe;
ocp_model.set('cost_W',   W);
ocp_model.set('cost_W_e', W_e);

% 默认参考（运行时外部逐 stage 覆盖）
ocp_model.set('cost_y_ref',    zeros(1, ny));
ocp_model.set('cost_y_ref_e',  zeros(1, ny_e));

%% 初值约束（触发 acados 生成 lbx_0 / ubx_0 S-function 端口）
%   Simulink 中 lbx_0 == ubx_0 == x_measured → x₀ = x_measured 状态反馈
x0 = [0, -1.75, 0, 10, 0, 0, 0, 0, 0, 0, 0];
ocp_model.set('constr_x0', x0);

%% 状态 / 控制边界
Jbx = eye(nx);
lbx = [-100000, -6, -100000, -100000, -100000, -100000, ...
       -7, -3.05, -3.05, -3.05, -3.05];
ubx = [ 100000,  6,  100000,  100000,  100000,  100000, ...
        7,  3.05,  3.05,  3.05,  3.05];

ocp_model.set('constr_Jbx', Jbx);
ocp_model.set('constr_lbx', lbx);
ocp_model.set('constr_ubx', ubx);

%% 控制动作边界约束（与 cbf_mpc_setup 保持严格一致）
Jbu = eye(nu);
lbu = [-7, -5, -5, -5, -5];
ubu = [ 7,  5,  5,  5,  5];

ocp_model.set('constr_Jbu', Jbu);
ocp_model.set('constr_lbu', lbu);
ocp_model.set('constr_ubu', ubu);

%% 非线性约束: [alpha_f; alpha_r; cbf]
lbh = [constraint.alpha_f_min, constraint.alpha_r_min, constraint.cbf_min];
ubh = [constraint.alpha_f_max, constraint.alpha_r_max, constraint.cbf_max];

ocp_model.set('constr_expr_h',  constraint.expr);
ocp_model.set('constr_lh',      lbh);
ocp_model.set('constr_uh',      ubh);

% 初始 stage
lbh0 = [constraint.alpha_f_min, constraint.alpha_r_min, constraint.cbf_min];
ubh0 = [constraint.alpha_f_max, constraint.alpha_r_max, constraint.cbf_max];
ocp_model.set('constr_expr_h_0', constraint.expr);
ocp_model.set('constr_lh_0',     lbh0);
ocp_model.set('constr_uh_0',     ubh0);

%% 为 CBF 约束添加松弛因子（Soft Constraint），解决多车阻碍或车道线边界冲突导致 QP 无解跑飞的问题
% CBF 是第 3 个非线性约束 (index = 3)。我们对下限进行松弛。
nh = 3;
nsh = 1;
Jsh = zeros(nh, nsh);
Jsh(3, 1) = 1;

ocp_model.set('constr_Jsh', Jsh);
ocp_model.set('constr_Jsh_0', Jsh);

% 松弛惩罚权重 (L1 & L2 混合惩罚)
% zl/zu: L1 惩罚（设为 1e5，足够大，保证平时保持硬约束，仅在无可行解的极限冲突下才触发松弛，s > 0）
% Zl/Zu: L2 惩罚（设为 1e3，保证求解稳定性）
zl = 1e6 * ones(nsh, 1);
zu = 1e5 * ones(nsh, 1);
Zl = 1e3 * ones(nsh, nsh);
Zu = 1e3 * ones(nsh, nsh);

ocp_model.set('cost_zl', zl);
ocp_model.set('cost_zu', zu);
ocp_model.set('cost_Zl', Zl);
ocp_model.set('cost_Zu', Zu);

ocp_model.set('cost_zl_0', zl);
ocp_model.set('cost_zu_0', zu);
ocp_model.set('cost_Zl_0', Zl);
ocp_model.set('cost_Zu_0', Zu);

ocp_model.model_struct

%% acados Solver Options
ocp_opts = acados_ocp_opts();
ocp_opts.set('parameter_values',           zeros(np, 1));
ocp_opts.set('param_scheme_N',             N);      % 逐 stage 参数: [x_obs,y_obs,a_s,σ_s]×N_obs
ocp_opts.set('nlp_solver',                 nlp_solver);
ocp_opts.set('nlp_solver_exact_hessian',   nlp_solver_exact_hessian);
ocp_opts.set('sim_method',                 sim_method);
ocp_opts.set('sim_method_num_stages',      4);
ocp_opts.set('sim_method_num_steps',       3);
ocp_opts.set('qp_solver',                  qp_solver);
ocp_opts.set('qp_solver_cond_N',           qp_solver_cond_N);
ocp_opts.set('nlp_solver_tol_stat',        1e-4);
ocp_opts.set('nlp_solver_tol_eq',          1e-4);
ocp_opts.set('nlp_solver_tol_ineq',        1e-4);
ocp_opts.set('nlp_solver_tol_comp',        1e-4);
ocp_opts.set('print_level',                0);

ocp_opts.opts_struct

%% 创建 OCP Solver
ocp = acados_ocp(ocp_model, ocp_opts);

% % % 为 Simulink 的 S-Function 外部输入端口生成展开后的边界变量
% % 1) 控制边界展开为 250 维 (50 steps * 5 controls)
% % lbu = repmat(lbu, 1, N);
% % ubu = repmat(ubu, 1, N);
% % 
% % 2) 非线性不等式约束边界展开为 150 维 (50 steps * 3 constraints)
% % lh = repmat(lbh, 1, N);
% % uh = repmat(ubh, 1, N);
% % lh0 = lbh0;
% % uh0 = ubh0;
