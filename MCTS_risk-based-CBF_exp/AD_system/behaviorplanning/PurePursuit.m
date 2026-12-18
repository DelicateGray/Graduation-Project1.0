function control_action = PurePursuit(vehicle_status,vehicle_reference,vehicle_parameter,preview_distance)
%PURPURE 纯跟踪算法  
%   输入参数：vehicle_info surroundingvehicleinfo结构体
%   输出参数：control_action 控制动作:前轮转角


L=vehicle_parameter.L;
theta=vehicle_status.fai;
reference_line=[vehicle_reference.s;vehicle_reference.d]';
vehicle_position=[vehicle_status.s,vehicle_status.d];

closest_index=findClosestPoint(reference_line,vehicle_position);

goal_point=findLookAheadPoint(reference_line,closest_index,vehicle_position,preview_distance);

% Pure Pursuit 计算转向角
alpha = atan2(goal_point(2) - vehicle_position(2), goal_point(1) - vehicle_position(1)) - theta;
delta = atan2(2 * L * sin(alpha), preview_distance);  % 转向角

control_action=delta;
end

% 查找路径上与车辆最近的点
function closest_index = findClosestPoint(path, car_position)
    distances = sqrt((path(:,1) - car_position(1)).^2 + (path(:,2) - car_position(2)).^2);
    [~, closest_index] = min(distances);
end


% 查找追踪点
function goal_point = findLookAheadPoint(path, closest_index, car_position, look_ahead_distance)
    goal_point = [];
    for i = closest_index:size(path, 1)
        distance = sqrt((path(i, 1) - car_position(1))^2 + (path(i, 2) - car_position(2))^2);
        if distance >= look_ahead_distance
            goal_point = path(i, :);
            break;
        end %如果小于最小距离，取最后一个参考点。
    end
    if isempty(goal_point)
        goal_point=path(6,:);
    end
end