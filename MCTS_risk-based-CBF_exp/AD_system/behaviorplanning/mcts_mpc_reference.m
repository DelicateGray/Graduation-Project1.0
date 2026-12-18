function packed_reference = mcts_mpc_reference(input)
%MCTS_MPC_REFERENCE Write the MCTS trajectory into the acados reference ports.
% Input order is the 60-by-4 MCTS output, y0_ref, y_ref, ye_ref and simulation time.

mpc_horizon = 50;
mpc_step = 0.05;
planner_period = 0.5;
stage_width = 17;
terminal_width = 11;
sample_count = 60;
tracked_states = 4;
trajectory_width = sample_count * tracked_states;
stage_end = trajectory_width + stage_width * mpc_horizon;
terminal_end = stage_end + terminal_width;

input = input(:);
trajectory = reshape(input(1:trajectory_width), sample_count, tracked_states);
trajectory(:,3) = unwrap(trajectory(:,3));
stage_reference = reshape(input(trajectory_width+1:stage_end), stage_width, mpc_horizon);
terminal_reference = input(stage_end+1:terminal_end);

phase_steps = 0;
if numel(input) > terminal_end
    planner_steps = round(planner_period / mpc_step);
    phase_steps = mod(round(input(terminal_end+1) / mpc_step), planner_steps);
end

% Advance along the held plan between MCTS updates.
plan_time = linspace(0, 3, sample_count);
mpc_time = (phase_steps + (0:mpc_horizon)) * mpc_step;
tracking_reference = interp1(plan_time, trajectory, mpc_time, 'linear').';
stage_reference(1:tracked_states,:) = tracking_reference(:,1:mpc_horizon);
terminal_reference(1:tracked_states) = tracking_reference(:,end);
packed_reference = [stage_reference(:); terminal_reference];
end
