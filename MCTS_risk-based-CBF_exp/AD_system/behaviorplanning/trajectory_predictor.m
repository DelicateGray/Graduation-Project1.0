function [obj_vehicle_info] = trajectory_predictor(obj_vehicle_info)
%TRAJECTORY_PREDICTOR 此处显示有关此函数的摘要
%   此处显示详细说明

num_obj_vehicle=obj_vehicle_info.obj_num;
for i=1:num_obj_vehicle
    obj_vehicle_info.obj(i).history_trajectory
    
end







end

