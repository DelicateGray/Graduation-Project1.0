function [decision_state,control_action] = POMDP_decision_making(surrounding_vehicle_info,ego_vehicle_info,last_action,risk_at)
%POMDP_DECISION_MAKING POMDP决策模型
%   surrounding_vehicle_info 周围车辆状态信息
%   ego_vehicle_info 自车状态信息

global behavior_planner;

ego_vehicle_status=ego_vehicle_info.status;

%% 初始化POMDP决策模型
if nargin < 4
    risk_at = [];
end
behavior_planner=POMDP(ego_vehicle_info,surrounding_vehicle_info,risk_at);

%% 配置模型以及初始化决策树
behavior_planner.add_configs(ego_vehicle_status,surrounding_vehicle_info,last_action);

%% 策略评估
behavior_planner.solve();

%% 策略选择
[control_seq,state_seq,semantic_control_seq]=behavior_planner.action_selector();
% state_seq = 0;
decision_state = state_seq;
control_action = semantic_control_seq;
end

