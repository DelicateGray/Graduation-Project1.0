function [Coordinate_trajectory,semantic_control_seq] = first_time_decision(vehicle_status, decision)
%FIRST_TIME_DECISION 此处显示有关此函数的摘要
%   此处显示详细说明

Ts= 0.5;
vx=vehicle_status.vx;
x=vehicle_status.x;
y=vehicle_status.y;
fai = vehicle_status.fai;

for i = 1 : 6
    if i ==1 
        Coordinate_trajectory(i,1) = x + vx * Ts;
        Coordinate_trajectory(i,2) = y;
        Coordinate_trajectory(i,3) = fai;
        Coordinate_trajectory(i,4) = vx;
    else
        Coordinate_trajectory(i,1) = Coordinate_trajectory(i-1,1) + vx * Ts;
        Coordinate_trajectory(i,2) = Coordinate_trajectory(i-1,2);
        Coordinate_trajectory(i,3) = Coordinate_trajectory(i-1,3);
        Coordinate_trajectory(i,4) = Coordinate_trajectory(i-1,4);

    end

end

semantic_control_seq = [decision,decision,decision,decision,decision,decision];

end

