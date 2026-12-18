import casadi.*

global Predictive_Horizon2;
global Control_Horizon2;
global Ts2;


Predictive_Horizon2  = 20;                     % 预测时域
Control_Horizon2     = 20;                     % 控制时域

%% Solver parameters
compile_interface = 'auto';
codgen_model = 'true';
nlp_solver = 'sqp_rti'; % sqp, sqp_rti
qp_solver = 'partial_condensing_hpipm';
    % full_condensing_hpipm, partial_condensing_hpipm, full_condensing_qpoases
nlp_solver_exact_hessian = 'false'; % false=gauss_newton, true=exact    
qp_solver_cond_N = 5; % for partial condensing
regularize_method = 'no_regularize';
%regularize_method = 'project';
%regularize_method = 'mirror';
%regularize_method = 'convexify';
% integrator type
sim_method = 'irk'; % erk, irk, irk_gnsf

%% model dynamics
[model,constraint] = upper_planner_model;

%% horizon parameters
N = Predictive_Horizon2;
T = Predictive_Horizon2*Ts2; % time horizon length
%% model to create the solver
ocp_model = acados_ocp_model();
ocp_model.set('name', model.name);
ocp_model.set('T', T);
%% symbolics
ocp_model.set('sym_x', model.sym_x);
ocp_model.set('sym_u', model.sym_u);
ocp_model.set('sym_p', model.sym_p);
ocp_model.set('sym_xdot', model.sym_xdot);

%% dynamics
if (strcmp(sim_method, 'erk'))
    ocp_model.set('dyn_type', 'explicit');
    ocp_model.set('dyn_expr_f', model.expr_f_expl);
else % irk irk_gnsf
    ocp_model.set('dyn_type', 'implicit');
    ocp_model.set('dyn_expr_f', model.expr_f_impl);
end

%% cost function
weight_X            = 10;                      % 纵向位移权重系数
weight_Y            = 10;                      % 横向位移权重系数
weight_YAW          = 1;                     % 横摆角权重系数
weight_Vx           = 10;                      % 纵向速度权重系数
weight_Vy           = 10;                      % 横向速度权重系数
weight_Du           = 50;                     % 转角变化率权重系数
% weight_DT           = 1;                      % 力矩变化率权重系数
weight_track        = 50;                     % 跟踪性能权重系数
weight_smooth       = 0;                      % 舒适性能权重系数
weight_risk         = 100;                     % 风险评估权重系数

% number of outputs is the concatenation of x and u
nx = model.nx;
nu = model.nu;
np = model.np;
ny = nx + nu;
ny_e = nx;

% stage 输出：y = [x; u; risk]
y_expr   = vertcat(model.sym_x, model.sym_u, model.total_risk);   % ny = nx + nu + 1
y_expr_e = vertcat(model.sym_x);                                  % ny_e = nx

% % The linear cost contributions is defined through Vx, Vu and Vz
% Vx               = zeros(ny, nx);
% Vx_e             = zeros(ny_e, nx);
% Vu               = zeros(ny, nu);

cost_type        = 'nonlinear_ls';
% Vx(1:nx,:)       = eye(nx);
% Vx_e(1:nx,:)     = eye(nx);
% Vu(nx+1:nx+nu,:) = eye(nu);

% Define cost on states and input
Q                = diag([ weight_X, weight_Y, 0, 0, 0, 0, 0]);
R                = eye(nu);
R(1, 1)          = weight_Du;
R(2, 2)          = weight_Du;

Qe               = diag([ weight_X, weight_Y, weight_YAW, weight_Vx, weight_Vy, 0, 0]);

ocp_model.set('cost_type', cost_type);
ocp_model.set('cost_type_e', cost_type);
ocp_model.set('cost_expr_y', y_expr);
ocp_model.set('cost_expr_y_e', y_expr_e);

% ocp_model.set('cost_Vx', Vx);
% ocp_model.set('cost_Vx_e', Vx_e);
% ocp_model.set('cost_Vu', Vu);

W                = blkdiag(weight_track.*Q, weight_smooth.*R, weight_risk);
W_e              = Qe;
ocp_model.set('cost_W', W);
ocp_model.set('cost_W_e', W_e);


y_ref            = [0, 0, 0, 10, 0, 0, 0, 0, 0, 0];  
y_ref_e          = [2.24, 0, 0, 10, 0, 0, 0];
% 
% y_ref(1) = 1; % set reference on 's' to 1 to push the car forward (progress)
ocp_model.set('cost_y_ref', y_ref);
ocp_model.set('cost_y_ref_e', y_ref_e);
%% 定义约束边界
% 初值约束
x1=[0,-1.75,0,10,0,0,0];
ocp_model.set('constr_x0', x1);

% 状态和控制动作边界约束
Jbx=eye(nx);
upper_lbx=[-100000,-5,-100000,-100000,-100000,-5,-0.6];
upper_ubx=[100000,5,100000,100000,100000,5,0.6];
 
ocp_model.set('constr_Jbx', Jbx);
ocp_model.set('constr_lbx', upper_lbx);
ocp_model.set('constr_ubx', upper_ubx);

%% 松弛
% nh       = 9;
% nsh      = 7;
% Jsh      = zeros(nh,nsh);
% Jsh(3,1) = 1;
% Jsh(4,2) = 1;
% Jsh(5,3) = 1;
% Jsh(6,4) = 1;
% Jsh(7,5) = 1;
% Jsh(8,6) = 1;
% Jsh(9,7) = 1;
% 
% ocp_model.set('constr_Jsh_0', Jsh);
% % L1 slack (linear term)
% ocp_model.set('cost_zl_0', 1000 * ones(nsh,1));
% ocp_model.set('cost_zu_0', 1000 * ones(nsh,1));
% % L2 slack (squared term)
% ocp_model.set('cost_Zl_0', 0 * ones(nsh,nsh));
% ocp_model.set('cost_Zu_0', 0 * ones(nsh,nsh));

% ocp_model.set('constr_Jsh', Jsh);
% % L1 slack (linear term)
% ocp_model.set('cost_zl', 150000 * ones(nsh,1));%100000
% ocp_model.set('cost_zu', 150000 * ones(nsh,1));
% % L2 slack (squared term)
% ocp_model.set('cost_Zl', 0 * ones(nsh,nsh));
% ocp_model.set('cost_Zu', 0 * ones(nsh,nsh));

ocp_model.model_struct

%% acados ocp set opts
ocp_opts = acados_ocp_opts();
%ocp_opts.set('compile_interface', compile_interface);
%ocp_opts.set('codgen_model', codgen_model);
ocp_opts.set('parameter_values', zeros(np,1));
ocp_opts.set('param_scheme_N', N);
ocp_opts.set('nlp_solver', nlp_solver);
ocp_opts.set('nlp_solver_exact_hessian', nlp_solver_exact_hessian); 
ocp_opts.set('sim_method', sim_method);
ocp_opts.set('sim_method_num_stages', 4);
ocp_opts.set('sim_method_num_steps', 3);
ocp_opts.set('qp_solver', qp_solver);
%ocp_opts.set('regularize_method', regularize_method);
ocp_opts.set('qp_solver_cond_N', qp_solver_cond_N);
ocp_opts.set('nlp_solver_tol_stat', 1e-4);
ocp_opts.set('nlp_solver_tol_eq', 1e-4);
ocp_opts.set('nlp_solver_tol_ineq', 1e-4);
ocp_opts.set('nlp_solver_tol_comp', 1e-4);
ocp_opts.set('print_level', 0);

ocp_opts.opts_struct

%% 建立优化问题
ocp = acados_ocp(ocp_model, ocp_opts);
