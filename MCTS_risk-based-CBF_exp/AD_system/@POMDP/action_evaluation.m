function is_available = action_evaluation(obj,vehicle_state,semantic_action)
%ACTION_EVALUATION 评估当前的动作是否可用，可用的话添加到信念树中
%   is_available 可用标志 1：可用  0：不可用
global lane_is_changed
Collision_buffer_distance = 2;
%% 当车处于两边车道时，无法向道路外行驶。
if obj.ego_vehicle_info.current_lane_id == -1
    if semantic_action == "AR" || semantic_action == "CR" || semantic_action == "DR"
        is_available_1 = 0;
    else
        is_available_1 = 1;
    end

elseif obj.ego_vehicle_info.current_lane_id == 1
    if semantic_action == "AL" || semantic_action == "CL" || semantic_action == "DL"
        is_available_1 = 0;
    else
        is_available_1 = 1;
    end
else
    is_available_1 = 1;
end

%% 车辆规定进制连续变道，至少需要在当前车道行驶一秒才能进行下一次变道
if lane_is_changed == 1
    if semantic_action == "AR" || semantic_action == "CR" || semantic_action == "DR"
        is_available_2 = 0;
    elseif semantic_action == "AL" || semantic_action == "CL" || semantic_action == "DL"
        is_available_2 = 0;
    else
        is_available_2 = 1;
    end
else
    is_available_2 = 1;
end

% %% 如果车辆与周围车辆发生碰撞，直接将动作删掉
% for i=1:obj.surrounding_vehicle_info.obj_num
%     surrounding_vehicle(i) = obj.surrounding_vehicle_info.obj(i);
%     distance = sqrt((next_state.s - surrounding_vehicle(i).ForwardSimulation.vehicle_status(depth).s)^2 + ...
%                         ((next_state.d - surrounding_vehicle(i).ForwardSimulation.vehicle_status(depth).d)^2));
%     if distance < Collision_buffer_distance
%         is_available_3 = 0;
%         break;
%     else
%         is_available_3 = 1;
%     end
% end


%以上情况任意一种不满足，该动作就不可用。
if is_available_1 ~= 1  || is_available_2 ~= 1%|| is_available_3 ~= 1
    is_available = 0;
else
    is_available = 1;
end

end

