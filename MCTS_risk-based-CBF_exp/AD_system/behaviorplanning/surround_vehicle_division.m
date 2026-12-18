function [surround_vehicle_info] = surround_vehicle_division(perception_info)
%SURROUND_VEHICLE_DIVIDE 此处显示有关此函数的摘要
%   此处显示详细说明
global surround_vehicle;
vehicle_num = 3;
vehicle_state_num = 4;
% max_vehicle_num = 32;
% history_traj_length = 20;
surround_vehicle_info=zeros(vehicle_num*vehicle_state_num,1); 

for i=1:vehicle_num
    surround_vehicle(i).state.x = perception_info((i-1)*4+1);
    surround_vehicle(i).state.y = perception_info((i-1)*4+2);
    surround_vehicle(i).state.vx = perception_info((i-1)*4+3);
    surround_vehicle(i).state.heading = perception_info((i-1)*4+4);
end


j=1;
for i=1:vehicle_num
    surround_vehicle_info(j)=surround_vehicle(i).state.x;
    j=j+1;
    surround_vehicle_info(j)=surround_vehicle(i).state.y;
    j=j+1;
    surround_vehicle_info(j)=surround_vehicle(i).state.vx;
    j=j+1;
    surround_vehicle_info(j)=surround_vehicle(i).state.heading;
    j=j+1;
end
%     surround_vehicle_info=surround_vehicle_info;
  
end


