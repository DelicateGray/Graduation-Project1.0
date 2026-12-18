function vehicle_next_status = transfer_model(obj,state,action)
% transfer_model 转移模型采用frenet坐标系下的运动学模型，参考文章
% NMPC for Racing Using a Singularity-Free Path-Parametric Model with Obstacle Avoidance.
% frenet坐标系下的动力学模型参考文章
% Motion planning and control for multi vehicle autonomous racing at high speeds.

% 第一个时刻变化小是因为alfa等于0.没参与d_dot的计算，有误差。
global fai_ref_func;
global kappa_ref_func;

T=obj.Ts;
 
Lf=obj.ego_vehicle_info.body_parameters.Lf;
Lr=obj.ego_vehicle_info.body_parameters.Lr;


vehicle_s=state.s;
vehicle_d=state.d;
vehicle_vx=state.vx;
vehicle_vs=state.vs;
vehicle_vd=state.vd;
vehicle_fai=state.fai;

delta=action(1);
accleration=action(2);

beta=atan((Lr/(Lf+Lr))*delta);

vx_next=vehicle_vx+accleration*T;

alfa=vehicle_fai-fai_ref_func(vehicle_s);  % 第一个时刻变化小是因为alfa等于0.没参与d_dot的计算，vehicle_fai=0。

s_dot=vx_next*cos(alfa+beta)/(1-kappa_ref_func(vehicle_s)*vehicle_d);
s_dot=full(s_dot);
d_dot=vx_next*sin(alfa+beta);
d_dot=full(d_dot);
fai_dot=vehicle_vx/Lr*sin(beta);



vehicle_next_status.s=vehicle_s+s_dot*T;
%vehicle_next_status.s=vehicle_s+vehicle_vx*T; %先换为Vx。
vehicle_next_status.d=vehicle_d+d_dot*T;
vehicle_next_status.vx=vx_next;
vehicle_next_status.vs=s_dot;
vehicle_next_status.vd=d_dot;
vehicle_next_status.fai=vehicle_fai+fai_dot*T;
vehicle_next_status.x=[];
vehicle_next_status.y=[];
vehicle_next_status.vy=[];
end

