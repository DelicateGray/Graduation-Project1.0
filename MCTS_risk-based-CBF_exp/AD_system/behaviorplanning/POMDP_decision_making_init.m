
global behavior_planner;

global lane_change_reach_1s

global surround_vehicle

surround_vehicle = struct();
surround_vehicle.state = struct('x', 0, 'y', 0, 'vx', 0, 'heading', 0);  % 当前状态
surround_vehicle.history = repmat(struct('x', NaN, 'y', NaN, 'vx', NaN, 'heading', NaN), 1, 0);  % 历史轨迹



lane_change_reach_1s = 0;
