function [model,constraint] = pathtracking_model()

import casadi.*
model = struct();
model_name = 'pathtracking_model';

global Ts;

model.name = model_name;
%% Vehicle Parameter
Re                  = 0.325;                  % 轮胎半径(单位:米)
M                   = 1430;                   % 汽车总质量(单位:千克)
Lf                  = 1.05;                   % 汽车质心到前轴的距离(单位:米)
Lr                  = 1.61;                   % 汽车质心到后轴的距离(单位:米)
Iz                  = 2059.2;                 % 整车绕车辆坐标系z轴的转动惯量(单位:)
Cf                  = 72000;                  % 汽车前轴的侧倾角刚度(单位:)
Cr                  = 57662;                  % 汽车后轴的侧倾角刚度(单位:)
% Cf                  = 25000;                  % 汽车前轴的侧倾角刚度(单位:)
% Cr                  = 19662;                  % 汽车后轴的侧倾角刚度(单位:)
dr                  = 1.55;                   % 左右轮距
Iw                  = 22.5;                   % 轮胎转动惯量

%% Controller Parameter
Control_dimension   = 5;                      % 控制变量维度
state_dimension     = 6;                      % 状态变量维度
parameter_dimension = 6;                     % 2*N N为障碍车的个数
Tire_number         = 4;                      % 轮胎数量
Normalize_T         = 100;                    % 力矩归一化系数
Normalize_u         = 0.1;                    % 转角归一化系数
Ts                  = 0.05;


%% define CasADI varible
x_tmp               = SX.sym('SV_tmp',state_dimension+Control_dimension);
u_tmp               = SX.sym('CV_tmp',Control_dimension);
dxdt                = SX.sym('dxdt',state_dimension+Control_dimension);
CV                  = SX.sym('control variable',Control_dimension);
SV                  = SX.sym('state variable',state_dimension+Control_dimension);
SV_dot              = SX.sym('state variable dot',state_dimension+Control_dimension);
p                   = SX.sym('controller parameter',parameter_dimension);


%% 侧偏角计算
alphaf    = (x_tmp(5)+Lf*x_tmp(6))/x_tmp(4)-(x_tmp(7)+Ts*u_tmp(1))*Normalize_u;
alphar    = (x_tmp(5)-Lr*x_tmp(6))/x_tmp(4);

%% 侧向力计算
Fy_F      = -2*Cf*alphaf;
Fy_R      = -2*Cr*alphar;

%% 纵向力计算
Fx_fl     = (x_tmp(8)+Ts*u_tmp(2))*Normalize_T/Re;
Fx_fr     = (x_tmp(9)+Ts*u_tmp(3))*Normalize_T/Re;
Fx_rl     = (x_tmp(10)+Ts*u_tmp(4))*Normalize_T/Re;
Fx_rr     = (x_tmp(11)+Ts*u_tmp(5))*Normalize_T/Re;


%% 状态空间方程函数建立
dxdt(1)    = x_tmp(4)*cos(x_tmp(3))-x_tmp(5)*sin(x_tmp(3)); %纵向位移
dxdt(2)    = x_tmp(4)*sin(x_tmp(3))+x_tmp(5)*cos(x_tmp(3)); %横向位移
dxdt(3)    = x_tmp(6);                                      %横摆角
dxdt(4)    = (Fx_fl+Fx_fr+Fx_rl+Fx_rr-Fy_F*sin((x_tmp(7)+Ts*u_tmp(1))*Normalize_u)+M*x_tmp(5)*x_tmp(6))/M;%纵向速度
dxdt(5)    = (Fy_R+Fy_F*cos((x_tmp(7)+Ts*u_tmp(1))*Normalize_u)-M*x_tmp(4)*x_tmp(6))/M;   %横向速度 
dxdt(6)    = (Lf*Fy_F-Lr*Fy_R)/Iz;        %横摆角速度+dr*(-Fx_fr-Fx_rr+Fx_fl+Fx_rl)/2
dxdt(7)    = u_tmp(1);
dxdt(8)    = u_tmp(2);
dxdt(9)    = u_tmp(3);
dxdt(10)   = u_tmp(4);
dxdt(11)   = u_tmp(5);

F_dxdt      = Function('dxdt',{x_tmp,u_tmp},{dxdt});

expr_f_expl = vertcat(F_dxdt(SV,CV));

expr_f_impl = expr_f_expl - SV_dot;
%% 约束初始化
%侧偏角约束
alpha_f    = (SV(5)+Lf*SV(6))/SV(4)-(SV(7)+Ts*CV(1))*Normalize_u;
alpha_r    = (SV(5)-Lr*SV(6))/SV(4);

constraint.alpha_f = Function('alpha_f', {SV, CV}, {alpha_f});
constraint.alpha_r = Function('alpha_r', {SV, CV}, {alpha_r});

% nonlinear constraint
constraint.alpha_f_min = -0.12;  % 最小前轮侧偏角 摩擦系数为0.3对应为0.06
constraint.alpha_f_max = 0.12;  % 最大前轮侧偏角

constraint.alpha_r_min = -0.12;  % 最小后轮侧偏角
constraint.alpha_r_max = 0.12;  % 最大后轮侧偏角

% %避障约束
% X                   = SV(1);
% Y                   = SV(2);
% 
% radius              = 1.5;
% obs_1_height        = 4;
% obs_1_width         = 2;
% CBF_coefficient     = 0.4; %和不确定性对比：0.4 不能超过0.85
% 
% X_next              = X+Ts*(SV(4)*cos(SV(3))-SV(5)*sin(SV(3)));
% Y_next              = Y+Ts*(SV(4)*sin(SV(3))+SV(5)*cos(SV(3)));
% 
% %障碍物1约束
% X_obs_1             = p(1);
% Y_obs_1             = p(2);
% 
% obs1_avoid         = sqrt(((X-X_obs_1)/obs_1_height)^2+((Y-Y_obs_1)/obs_1_width)^2)-radius;
% 
% % 避障CBF
% 
% H_next_obs1        = sqrt(((X_next-X_obs_1)/obs_1_height)^2+((Y_next-Y_obs_1)/obs_1_width)^2)-radius;
% H_obs1             = sqrt(((X-X_obs_1)/obs_1_height)^2+((Y-Y_obs_1)/obs_1_width)^2)-radius;
% obs1_avoid_cbf     = H_next_obs1-(1-CBF_coefficient)*H_obs1;
% 
% %障碍物2约束
% obs_2_height       = 4;
% obs_2_width        = 2;
% 
% X_obs_2            = p(3);
% Y_obs_2            = p(4);
% 
% obs2_avoid         = sqrt(((X-X_obs_2)/obs_2_height)^2+((Y-Y_obs_2)/obs_2_width)^2)-radius;
% 
% % 避障CBF
% H_next_obs2        = sqrt(((X_next-X_obs_2)/obs_2_height)^2+((Y_next-Y_obs_2)/obs_2_width)^2)-radius;
% H_obs2             = sqrt(((X-X_obs_2)/obs_2_height)^2+((Y-Y_obs_2)/obs_2_width)^2)-radius;
% obs2_avoid_cbf     = H_next_obs2-(1-CBF_coefficient)*H_obs2;
% 
% %障碍物3约束
% obs_3_height       = 4;
% obs_3_width        = 2;
% 
% X_obs_3            = p(5);
% Y_obs_3            = p(6);
% 
% obs3_avoid         = sqrt(((X-X_obs_3)/obs_3_height)^2+((Y-Y_obs_3)/obs_3_width)^2)-radius;
% 
% % 避障CBF
% H_next_obs3        = sqrt(((X_next-X_obs_3)/obs_3_height)^2+((Y_next-Y_obs_3)/obs_3_width)^2)-radius;
% H_obs3             = sqrt(((X-X_obs_3)/obs_3_height)^2+((Y-Y_obs_3)/obs_3_width)^2)-radius;
% obs3_avoid_cbf     = H_next_obs3-(1-CBF_coefficient)*H_obs3;
% 
% %障碍物4约束
% obs_4_height       = 4;
% obs_4_width        = 2;
% 
% X_obs_4            = p(7);
% Y_obs_4            = p(8);
% 
% obs4_avoid         = sqrt(((X-X_obs_4)/obs_4_height)^2+((Y-Y_obs_4)/obs_4_width)^2)-radius;
% 
% % 避障CBF
% H_next_obs4        = sqrt(((X_next-X_obs_4)/obs_4_height)^2+((Y_next-Y_obs_4)/obs_4_width)^2)-radius;
% H_obs4             = sqrt(((X-X_obs_4)/obs_4_height)^2+((Y-Y_obs_4)/obs_4_width)^2)-radius;
% obs4_avoid_cbf     = H_next_obs4-(1-CBF_coefficient)*H_obs4;
% 
% %障碍物5约束
% obs_5_height       = 4;
% obs_5_width        = 2;
% 
% X_obs_5            = p(9);
% Y_obs_5            = p(10);
% 
% obs5_avoid         = sqrt(((X-X_obs_5)/obs_5_height)^2+((Y-Y_obs_5)/obs_5_width)^2)-radius;
% 
% % 避障CBF
% H_next_obs5        = sqrt(((X_next-X_obs_5)/obs_5_height)^2+((Y_next-Y_obs_5)/obs_5_width)^2)-radius;
% H_obs5             = sqrt(((X-X_obs_5)/obs_5_height)^2+((Y-Y_obs_5)/obs_5_width)^2)-radius;
% obs5_avoid_cbf     = H_next_obs5-(1-CBF_coefficient)*H_obs5;
% 
% %障碍物6约束
% obs_6_height       = 4;
% obs_6_width        = 2;
% 
% X_obs_6            = p(11);
% Y_obs_6            = p(12);
% 
% obs6_avoid         = sqrt(((X-X_obs_6)/obs_6_height)^2+((Y-Y_obs_6)/obs_6_width)^2)-radius;
% 
% % 避障CBF
% H_next_obs6        = sqrt(((X_next-X_obs_6)/obs_6_height)^2+((Y_next-Y_obs_6)/obs_6_width)^2)-radius;
% H_obs6             = sqrt(((X-X_obs_6)/obs_6_height)^2+((Y-Y_obs_6)/obs_6_width)^2)-radius;
% obs6_avoid_cbf     = H_next_obs6-(1-CBF_coefficient)*H_obs6;
% 
% %障碍物7约束
% obs_7_height       = 4;
% obs_7_width        = 2;
% 
% X_obs_7            = p(13);
% Y_obs_7            = p(14);
% 
% obs7_avoid         = sqrt(((X-X_obs_7)/obs_7_height)^2+((Y-Y_obs_7)/obs_7_width)^2)-radius;
% 
% % 避障CBF
% H_next_obs7        = sqrt(((X_next-X_obs_7)/obs_7_height)^2+((Y_next-Y_obs_7)/obs_7_width)^2)-radius;
% H_obs7             = sqrt(((X-X_obs_7)/obs_7_height)^2+((Y-Y_obs_7)/obs_7_width)^2)-radius;
% obs7_avoid_cbf     = H_next_obs7-(1-CBF_coefficient)*H_obs7;
% 
% 
constraint.expr          = vertcat(alpha_f, alpha_r);
% 
% 
% constraint.obs_avoid_min = 0;        % 障碍物间距
% constraint.obs_avoid_max = 1E15;     % 障碍物间距

% 在 pathtracking_model.m 中
A_noncrossable = 10;
A_long = 1.5;
sigma_long = 10;
sigma_later = 4;
risk_field = 0;

for i = 1:2:6
    rel_x = SV(1) - p(i);
    rel_y = SV(2) - p(i+1);
    
    risk_alpha = A_noncrossable * exp(-(rel_x^2/(2*sigma_long^2) + rel_y^2/(2*sigma_later^2)));
    risk_beta = A_noncrossable * A_long * exp(-(rel_x^2/(2*sigma_long^2) + rel_y^2/(2*sigma_later^2)));
    
    risk_field = if_else(rel_x < 0, risk_field + risk_alpha, risk_field + risk_beta);
end
risk_field = 0;

% % 添加数值保护
% risk_field = if_else(risk_field > 1e10, 1e10, risk_field);
% risk_field = if_else(risk_field < -1e10, -1e10, risk_field);
% risk_field = if_else(isnan(risk_field), 0, risk_field);

model.risk = risk_field;


model.nx             = state_dimension+Control_dimension;
model.nu             = Control_dimension;
model.np             = parameter_dimension;
model.sym_x          = SV;
model.sym_xdot       = SV_dot;
model.sym_u          = CV;
model.sym_p          = p;
model.expr_f_expl    = expr_f_expl;
model.expr_f_impl    = expr_f_impl;

end