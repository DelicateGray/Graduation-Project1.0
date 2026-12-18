function vehicle_next_status = ForwardSimulation(vehicle_status,control_action,vehicle_parameter)
%FORWARDSIMULATION 
%   此处显示详细说明

T=0.5;
Lf=vehicle_parameter.Lf;
Lr=vehicle_parameter.Lr;


vehicle_s=vehicle_status.s;
vehicle_d=vehicle_status.d;
vehicle_vx=vehicle_status.vx;
vehicle_vs=vehicle_status.vs;
vehicle_vd=vehicle_status.vd;
vehicle_fai=vehicle_status.fai;

delta=control_action;
beta=atan((Lr\(Lf+Lr))*tan(delta));

vehicle_next_status.s=vehicle_s+vehicle_vs*T;
vehicle_next_status.d=vehicle_d+vehicle_vd*T;
vehicle_next_status.vx=vehicle_status.vx;
vehicle_next_status.vs=vehicle_status.vs;
vehicle_next_status.vd=vehicle_status.vd;
vehicle_next_status.fai=vehicle_fai+vehicle_vx\Lr*sin(beta)*T;
vehicle_next_status.x=[];
vehicle_next_status.y=[];
vehicle_next_status.vy=[];

end

