function add_configs(obj,ego_vehicle_status,surrounding_vehicle_info,last_action)
%ADD_CONFIGS 此处显示有关此函数的摘要
%   此处显示详细说明

obj.max_iteration=150;
obj.Ts=0.5;
obj.decision_making_tree=state_tree(ego_vehicle_status,surrounding_vehicle_info.predictive_depth,last_action);
obj.desired_speed=18;   %期望速度为16m/s
obj.discount_factor=0.7;

end

