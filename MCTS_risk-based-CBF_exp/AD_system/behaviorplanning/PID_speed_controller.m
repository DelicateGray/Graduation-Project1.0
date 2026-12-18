function acceleration = PID_speed_controller(vehicle_speed,desired_speed)
%IDM 此处显示有关此函数的摘要
%   此处显示详细说明

P=0.4;
I=0;
D=0;

acceleration=P*(desired_speed-vehicle_speed);
end

