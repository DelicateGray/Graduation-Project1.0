function layout = exp_probe_actor_state(stop_time)
%EXP_PROBE_ACTOR_STATE 探测 PreScan 周车 Path 输出向量的维度与各分量含义，并记录自车初始位姿/车速。
%   在 exp_patch_model 之后、exp_patch_actors 之前运行一次（原 GUI 场景，3 s 仿真）。
%   临时添加的 To Workspace 块不保存（结束时 close_system(mdl,0)）。
%   输出：exp\config\actor_state_layout.mat（layout, ego），并打印匹配表，需人工确认。
if nargin < 1, stop_time = 3; end
proj = exp_project_root(); cd(proj); mdl = 'automatic_driving_cs';
actors = {'Audi_A8_Sedan_1', 'Lexus_LS_600h_F_Sport_1', 'Volvo_XC60_1'};
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(fullfile(proj, [mdl '.slx']));
cleanup = onCleanup(@() close_system(mdl, 0));
E = exp_default_config(); E.stop_time = stop_time; E.planner = 'mcts'; E.controller = 'tracking';
exp_prepare_run(E);

%% 1) 编译取 Path 输出维度 / 是否为总线
feval(mdl, [], [], [], 'compile');
term = onCleanup(@() feval(mdl, [], [], [], 'term'));
W = zeros(1,3); busT = cell(1,3);
for i = 1:3
    ph = get_param([mdl '/' actors{i} '/Path'], 'PortHandles');
    W(i) = get_param(ph.Outport(1), 'CompiledPortWidth');
    busT{i} = get_param(ph.Outport(1), 'CompiledBusType');
end
clear term
fprintf('Path 输出宽度：%s；总线类型：%s\n', mat2str(W), strjoin(busT, ', '));
if any(~strcmp(busT, 'NOT_BUS'))
    warning('Path 输出为总线，exp_patch_actors 的 Mux 方案不可直接使用，见指令文档 §5.3 备选方案。');
end

%% 2) 临时记录：周车 1 的 Path 输出与 SELF 传感器（x, y, rotz, velocity, heading）
sys = [mdl '/' actors{1}];
add_block('simulink/Sinks/To Workspace', [sys '/PROBE_path'], 'VariableName', 'pr_path', 'SaveFormat', 'Array', 'SampleTime', '0.01');
add_line(sys, 'Path/1', 'PROBE_path/1', 'autorouting', 'on');
sel = [1 2 6 10 11];   % SELF_Demux: x, y, rotz[deg], velocity, heading[deg]
add_block('simulink/Signal Routing/Mux', [sys '/PROBE_mux'], 'Inputs', '5');
for k = 1:5, add_line(sys, sprintf('SELF_Demux/%d', sel(k)), sprintf('PROBE_mux/%d', k), 'autorouting', 'on'); end
add_block('simulink/Sinks/To Workspace', [sys '/PROBE_self'], 'VariableName', 'pr_self', 'SaveFormat', 'Array', 'SampleTime', '0.01');
add_line(sys, 'PROBE_mux/1', 'PROBE_self/1', 'autorouting', 'on');

in = Simulink.SimulationInput(mdl);
in = in.setModelParameter('StopTime', num2str(stop_time), 'ReturnWorkspaceOutputs', 'on');
out = sim(in);
A = out.get('pr_path'); S = out.get('pr_self');
vs = out.get('lg_vehicle_status');
clear cleanup

%% 3) 匹配
n = min(size(A,1), size(S,1)); A = A(1:n,:); S = S(1:n,:);
cand = struct('name', {'x','y','yaw_rad','yaw_deg','v'}, 'ref', {S(:,1), S(:,2), deg2rad(S(:,3)), S(:,3), S(:,4)});
fprintf('\n Path 分量 | 与 SELF 信号的平均绝对差（越小越匹配）\n');
fprintf('   idx  ' ); fprintf('%10s', cand.name); fprintf('   范围\n');
err = zeros(size(A,2), numel(cand));
for c = 1:size(A,2)
    for j = 1:numel(cand), err(c,j) = mean(abs(A(:,c) - cand(j).ref)); end
    fprintf('   %3d  ', c); fprintf('%10.3g', err(c,:)); fprintf('   [%.3g, %.3g]\n', min(A(:,c)), max(A(:,c)));
end
[~, ix] = min(err(:,1)); [~, iy] = min(err(:,2));
[ey_r, iyr] = min(err(:,3)); [ey_d, iyd] = min(err(:,4));
[~, iv] = min(err(:,5));
layout = struct('x', ix, 'y', iy, 'yaw', 0, 'yaw_scale', 1, 'vx', iv, 'vy', 0, 'v', 0, 'vel_frame', 'world', 'width', W(1));
if ey_r <= ey_d, layout.yaw = iyr; layout.yaw_scale = 1; else, layout.yaw = iyd; layout.yaw_scale = 180/pi; end
if iv + 1 <= size(A,2) && max(abs(A(:,iv+1))) < 0.5, layout.vy = iv + 1; end
fprintf('\n建议 layout：x=%d y=%d yaw=%d(scale %.4g) vx=%d vy=%d\n', layout.x, layout.y, layout.yaw, layout.yaw_scale, layout.vx, layout.vy);
fprintf('!! 请人工核对：周车做直线运动时 vy 分量应接近 0；若 Path 有 9/12/15 维，常见顺序为 [x y z roll pitch yaw ...速度...]。\n');

ego = struct('x0', vs.signals.values(1,1), 'y0', vs.signals.values(1,2), 'v0', vs.signals.values(1,4));
fprintf('自车初始：x0=%.2f y0=%.2f v0=%.2f m/s（核对 vehicle_status 第 4 维是否为 m/s）\n', ego.x0, ego.y0, ego.v0);
out = fullfile(proj, 'exp', 'config', 'actor_state_layout.mat');
save(out, 'layout', 'ego', 'A', 'S');
fprintf('已保存 %s\n', out);
end
