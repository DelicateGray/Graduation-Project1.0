function R = simulate(obj,state,max_depth,depth)
%SIMULATE 此处显示有关此函数的摘要
%   此处显示详细说明

if depth > max_depth
    R=0;
    return;
end

%% 蒙特卡洛树搜索算法，刚开始没有动作剪枝。
if isempty(state.children)
    for i=1:obj.Action_number
        semantic_action=obj.Action(i);
        is_available=obj.action_evaluation(state.state,semantic_action);
        if is_available == 1
            control_action=obj.driver_model(state.state,semantic_action);
            next_state=obj.transfer_model(state.state,control_action);
            obj.decision_making_tree.add_state_node(next_state,control_action,semantic_action,...
                                                obj.decision_making_tree.nid+1,...
                                                "tree_node_"+string(obj.decision_making_tree.nid+1),...
                                                state,0,0,depth+1); %添加节点时值函数V和访问次数N都等于0
        end
    end
    R=obj.rollout(state.state,state.semantic_action,max_depth,depth);
    return;
end

%选取状态节点
next_state_node = UCB_choice(state.children,state.semantic_action);

Reward = obj.reward_function(state.state,state.semantic_action,next_state_node.state,next_state_node.semantic_action,depth);

R = Reward + obj.discount_factor * obj.simulate(next_state_node,max_depth,depth+1);

next_state_node.N = next_state_node.N + 1;
next_state_node.V = next_state_node.V + (R-next_state_node.V)/next_state_node.N;

end

