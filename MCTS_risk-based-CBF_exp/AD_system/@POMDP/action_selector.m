function [control_seq,state_seq,semantic_control_seq] = action_selector(obj)
%ACTION_SELECTOR Extract a complete trajectory from the evaluated MCTS tree.

node = obj.decision_making_tree.root;
state = node.state;
last_action = node.semantic_action;
horizon = obj.decision_making_tree.max_depth;
control_seq = zeros(horizon, 2);
semantic_control_seq = strings(1, horizon);

for depth = 1:horizon
    visited = [];
    if ~isempty(node) && ~isempty(node.children)
        children = node.children;
        visited = children([children.N] > 0);
    end

    if isempty(visited)
        % A finite tree search may leave the chosen branch unexpanded.
        % Complete it with legal transitions scored by the same reward.
        [action,state,semantic_action] = best_continuation(obj,state,last_action,depth);
        node = [];
    else
        [~, best] = max([visited.V]);
        node = visited(best);
        action = node.action;
        state = node.state;
        semantic_action = node.semantic_action;
    end

    control_seq(depth,:) = action;
    state_seq(depth) = state;
    semantic_control_seq(depth) = semantic_action;
    last_action = semantic_action;
end
end

function [action,next_state,semantic_action] = best_continuation(obj,state,last_action,depth)
best_reward = -Inf;
for candidate = obj.Action
    if ~obj.action_evaluation(state,candidate)
        continue
    end
    candidate_action = obj.driver_model(state,candidate);
    candidate_state = obj.transfer_model(state,candidate_action);
    reward = obj.reward_function(state,last_action,candidate_state,candidate,depth);
    if reward > best_reward
        best_reward = reward;
        action = candidate_action;
        next_state = candidate_state;
        semantic_action = candidate;
    end
end
end
