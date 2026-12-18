function R=rollout(obj,last_state,last_semantic_action,max_depth,depth)
%ROLLOUT 
%   last_state:上一个时刻的状态
%   last_semantic_action：上一个时刻的语义动作
if depth > max_depth
    R = 0;
    return
end

%% 如果是初始时刻的动作选择，

if isempty(last_semantic_action)  %只有仿真的第一个时刻是这种情况
    semantic_action = rand_choice(obj.Action);
else
    if depth == 1
        semantic_action = rand_choice(obj.Action);
    else
        semantic_action = last_semantic_action;
    end
end

control_action = obj.driver_model(last_state,semantic_action);

next_state = obj.transfer_model(last_state,control_action);

R = obj.reward_function(last_state,last_semantic_action,next_state,semantic_action,depth);

R = R + obj.discount_factor * obj.rollout(next_state,semantic_action,max_depth,depth+1);

end

