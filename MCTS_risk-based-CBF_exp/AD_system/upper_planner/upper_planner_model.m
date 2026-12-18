function [model,constraint] = upper_planner_model()

import casadi.*
model = struct();
model_name = 'upper_planner_model';

global Ts2;

model.name = model_name;

%% Vehicle Parameter
% Re                  = 0.325;                  % 轮胎半径(单位:米)
% M                   = 1430;                   % 汽车总质量(单位:千克)
L                     = 2.66;
Lf                    = 1.05;                   % 汽车质心到前轴的距离(单位:米)
% Lr                  = 1.61;                   % 汽车质心到后轴的距离(单位:米)
% Iz                  = 2059.2;                 % 整车绕车辆坐标系z轴的转动惯量(单位:)
% Cf                  = 72000;                  % 汽车前轴的侧倾角刚度(单位:)
% Cr                  = 57662;                  % 汽车后轴的侧倾角刚度(单位:)
% % Cf                  = 25000;                  % 汽车前轴的侧倾角刚度(单位:)
% % Cr                  = 19662;                  % 汽车后轴的侧倾角刚度(单位:)
% dr                  = 1.55;                   % 左右轮距
% Iw                  = 22.5;                   % 轮胎转动惯量

%% Controller Parameter
Control_dimension   = 2;                      % 控制变量维度
state_dimension     = 5;                      % 状态变量维度
parameter_dimension = 14;                     % 2*N N为障碍车的个数
% Tire_number         = 4;                      % 轮胎数量
% Normalize_T         = 100;                    % 力矩归一化系数
% Normalize_u         = 0.1;                    % 转角归一化系数
Ts2                  = 0.2;


%% define CasADI varible
x_tmp               = SX.sym('SV_tmp',state_dimension+Control_dimension);
u_tmp               = SX.sym('CV_tmp',Control_dimension);
dxdt                = SX.sym('dxdt',state_dimension+Control_dimension);
CV                  = SX.sym('control variable',Control_dimension);
SV                  = SX.sym('state variable',state_dimension+Control_dimension);
SV_dot              = SX.sym('state variable dot',state_dimension+Control_dimension);
p                   = SX.sym('controller parameter',parameter_dimension);


%% 侧偏角计算
% alphaf    = (x_tmp(5)+Lf*x_tmp(6))/x_tmp(4)-(x_tmp(7)+Ts*u_tmp(1))*Normalize_u;
% alphar    = (x_tmp(5)-Lr*x_tmp(6))/x_tmp(4);
% 
%% 侧向力计算
% Fy_F      = -2*Cf*alphaf;
% Fy_R      = -2*Cr*alphar;
% 
%% 纵向力计算
% Fx_fl     = (x_tmp(8)+Ts*u_tmp(2))*Normalize_T/Re;
% Fx_fr     = (x_tmp(9)+Ts*u_tmp(3))*Normalize_T/Re;
% Fx_rl     = (x_tmp(10)+Ts*u_tmp(4))*Normalize_T/Re;
% Fx_rr     = (x_tmp(11)+Ts*u_tmp(5))*Normalize_T/Re;

%% 状态空间方程函数建立
dxdt(1)    = x_tmp(4)*cos(x_tmp(3))-x_tmp(5)*sin(x_tmp(3)); %纵向位移
dxdt(2)    = x_tmp(4)*sin(x_tmp(3))+x_tmp(5)*cos(x_tmp(3)); %横向位移
dxdt(3)    = x_tmp(4)*tan(u_tmp(2))/L;                       %横摆角
dxdt(4)    = u_tmp(1);                                     %纵向速度
dxdt(5)    = (tan(u_tmp(2))*Lf-x_tmp(5))*x_tmp(4)/L;       %横向速度 
dxdt(6)    = u_tmp(1);                                     %纵向加速度
dxdt(7)    = u_tmp(2);                                     %前轮转角

F_dxdt      = Function('dxdt',{x_tmp,u_tmp},{dxdt});

expr_f_expl = vertcat(F_dxdt(SV,CV));

expr_f_impl = expr_f_expl - SV_dot;

%% TTC风险计算函数
X                   = SV(1);
Y                   = SV(2);
YAW                 = SV(3);  % 横摆角
Vx                  = SV(4);  % 纵向速度
Vy                  = SV(5);  % 横向速度


% 计算车辆在地面坐标系下的速度分量
V_global_x = Vx * cos(YAW) - Vy * sin(YAW);
V_global_y = Vx * sin(YAW) + Vy * cos(YAW);

% 车辆安全半径
vehicle_radius = 1.5;
obs_radius_default = 1.5;

% 初始化总风险值
total_risk = SX(0);

% 对每个障碍物计算TTC风险
for i = 1:7
    obs_x = p(2*i-1);
    obs_y = p(2*i);
    rel_x = obs_x - X;
    rel_y = obs_y - Y;
    distance = sqrt(rel_x^2 + rel_y^2);
    % 假设障碍物静止 -> 相对速度 (符号)
    rel_vx = -V_global_x;
    rel_vy = -V_global_y;
    % closing speed (点积 / distance)，加小值避免除零
    closing_speed = (rel_x * rel_vx + rel_y * rel_vy) / (distance + 1e-6);
    safe_distance = vehicle_radius + obs_radius_default;
    % ttc 符号表达式（若不是靠近则置为大值）
    ttc = if_else(closing_speed > 0, (distance - safe_distance) / (closing_speed + 1e-6), 1e6);
    % 将 ttc 转换为风险值（指数衰减）
    risk_i = if_else(ttc < 1e5, exp(-ttc / 2.0), 0);
    total_risk = total_risk + risk_i;
end

% 将总风险值保存到模型
model.total_risk = total_risk;

model.nx             = state_dimension+Control_dimension;
model.nu             = Control_dimension;
model.np             = parameter_dimension;
model.sym_x          = SV;
model.sym_xdot       = SV_dot;
model.sym_u          = CV;
model.sym_p          = p;
model.expr_f_expl    = expr_f_expl;
model.expr_f_impl    = expr_f_impl;

% constraint placeholder if you need later (empty for now)
constraint = struct();

end