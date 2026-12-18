function Reward = reward_function(obj,~,last_semantic_action,next_state,semantic_action,depth)
%REWARD_FUNCTION Score an MCTS transition after applying the selected action.

collision_radius_squared = 2^2;
collision_penalty = 0;
vehicles = obj.surrounding_vehicle_info;
for i = 1:vehicles.obj_num
    vehicle = vehicles.obj(i);
    if isfield(vehicle, 'active') && ~vehicle.active
        continue
    end
    predicted = vehicle.ForwardSimulation.vehicle_status(depth);
    separation_squared = (next_state.s - predicted.s)^2 + (next_state.d - predicted.d)^2;
    if separation_squared < collision_radius_squared
        collision_penalty = -8000;
        break
    end
end

risk_penalty = 0;
if ~isempty(obj.risk_at)
    global x_ref_func y_ref_func fai_ref_func
    reference_heading = full(fai_ref_func(next_state.s));
    x = full(x_ref_func(next_state.s)) - next_state.d * sin(reference_heading);
    y = full(y_ref_func(next_state.s)) + next_state.d * cos(reference_heading);
    risk = obj.risk_at(y, x);
    if isfinite(risk)
        risk_penalty = -2000 * risk;
    end
end

speed_penalty = -40 * (next_state.vx - obj.desired_speed)^2;

comfort_penalty = 0;
if ~isempty(last_semantic_action) && ~strcmp(last_semantic_action, semantic_action)
    [last_lateral, last_longitudinal] = obj.action_separation(last_semantic_action);
    [lateral, longitudinal] = obj.action_separation(semantic_action);
    if last_lateral ~= lateral && last_longitudinal ~= longitudinal
        comfort_penalty = -300;
    elseif last_longitudinal ~= longitudinal
        comfort_penalty = -30;
    elseif last_lateral ~= lateral
        comfort_penalty = -250;
    end
end

Reward = collision_penalty + risk_penalty + speed_penalty + comfort_penalty;
end
