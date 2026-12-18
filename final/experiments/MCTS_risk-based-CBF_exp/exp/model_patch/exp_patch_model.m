function exp_patch_model()
%EXP_PATCH_MODEL 对 MCTS_risk-based-CBF_exp\automatic_driving_cs.slx 做程序化修改（只运行一次，可重复运行）。
%   1) 4 个 Interpreted MATLAB Function 改为新函数，并修改输出维度；
%   2) 控制链路采样时间 0.05 → 0.025；
%   3) 添加 To Workspace 日志块（lg_*）；
%   4) 打印仍为 0.05 s 的块与关键块的注释状态，供人工核对。
%   运行前先备份 slx；不修改 PreScan 生成的车辆/传感器子系统（周车覆盖见 exp_patch_actors）。
proj = exp_project_root(); cd(proj);
[~, pn] = fileparts(proj);
assert(endsWith(pn, '_exp'), '只允许修改 *_exp 副本：%s', proj);
mdl = 'automatic_driving_cs';
f = fullfile(proj, [mdl '.slx']);
bak = [f '.bak_before_exp_patch'];
if ~isfile(bak), copyfile(f, bak); fprintf('已备份 %s\n', bak); end
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(f);

bp = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', 'Behavior Planner');
assert(numel(bp) == 1, '未找到唯一的 Behavior Planner 子系统');
ctrl = get_param(bp{1}, 'Parent');
nmpc = [ctrl '/NMPC Planner&Controller'];
fprintf('控制器子系统：%s\n', ctrl);

%% 1) 函数替换
setp([ctrl '/Target Vehicle Trajectory Predicter'], 'MATLABFcn', 'prediction_provider', 'OutputDimensions', '672');
setp([ctrl '/Behavior Planner/POMDP Behavior Planner'], 'MATLABFcn', 'long_horizon_planner(u)', 'OutputDimensions', '244');
setp([ctrl '/MCTS_MPC_Reference'], 'MATLABFcn', 'mpc_reference_patent', 'OutputDimensions', '861');
setp([ctrl '/compute_edrf_params'], 'MATLABFcn', 'compute_ctl_risk_params', 'OutputDimensions', '816');
wire_prediction_clock(ctrl);

%% 2) 采样时间 0.05 -> 0.025
for n = {'Constant', 'Constant1', 'zero_pad', 'MPC_Clock'}
    setp([ctrl '/' n{1}], 'SampleTime', '0.025');
end
for n = {'Rate Transition2', 'Rate Transition3', 'Rate Transition4', 'Rate Transition5', 'Rate Transition7', 'Rate Transition9'}
    setp([ctrl '/' n{1}], 'OutPortSampleTime', '0.025');
end
for n = {'lbh', 'lbh0', 'lbu', 'lbx', 'ubh', 'ubh0', 'ubu', 'ubx'}
    setp([nmpc '/' n{1}], 'SampleTime', '0.025');
end

%% 3) 日志块
y = 2000;
tags = {'vehicle_status', 'surround_vehicle_info', 'decision_result', 'traj_params', ...
        'targetvehicle_traj_under_uncertainty', 'targetvehicle_traj'};
for k = 1:numel(tags)
    fb = [ctrl '/EXPFROM_' tags{k}];
    if getSimulinkBlockHandle(fb) == -1
        add_block('simulink/Signal Routing/From', fb, 'GotoTag', tags{k}, 'Position', [3200 y 3300 y+25]);
    end
    ph = get_param(fb, 'PortHandles');
    add_log(ctrl, ph.Outport(1), tags{k}, [3400 y 3500 y+25]);
    y = y + 60;
end
sf = [nmpc '/S-Function'];
ph = get_param(sf, 'PortHandles');
onames = {'u0', 'xtraj', 'status', 'kkt', 'x1', 'cpu', 'sqp'};
assert(numel(ph.Outport) == 7, 'S-Function 输出端口数为 %d（应为 7），请先按 exp_build_solver 重建求解器', numel(ph.Outport));
for k = 1:7
    add_log(nmpc, ph.Outport(k), onames{k}, [1500 400+60*k 1600 425+60*k]);
end
% 根层碰撞检测（CollisionDetection -> Bus Selector -> Stop Simulation）
bs = [mdl '/Bus Selector'];
if getSimulinkBlockHandle(bs) ~= -1
    ph = get_param(bs, 'PortHandles');
    add_log(mdl, ph.Outport(1), 'collision', [600 1400 700 1425]);
else
    warning('根层未找到 Bus Selector（碰撞检测），请手动为 CollisionDetection 输出添加 To Workspace: lg_collision');
end

%% 4) 核对信息
fprintf('\n--- 仍为 0.05 s 的块（应只剩与 PreScan/CarSim 无关的旧块或已注释块）---\n');
b1 = find_system(ctrl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'SampleTime', '0.05');
b2 = find_system(ctrl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'OutPortSampleTime', '0.05');
bb = [b1; b2];
for k = 1:numel(bb)
    fprintf('  %s  (Commented=%s)\n', strrep(bb{k}, newline, ' '), get_param(bb{k}, 'Commented'));
end
fprintf('\n--- 关键块注释状态（ReferenceTrackGenerator1 与 risk based MPC 应为 on）---\n');
for n = {'ReferenceTrackGenerator1', 'risk based MPC', 'straightway_reference', 'straightway_reference(backup)', 'plot_road'}
    b = [ctrl '/' n{1}];
    if getSimulinkBlockHandle(b) ~= -1, fprintf('  %-32s Commented=%s\n', n{1}, get_param(b, 'Commented')); end
end
save_system(mdl);
fprintf('\n已保存 %s\n', f);
end

function setp(b, varargin)
if getSimulinkBlockHandle(b) == -1
    warning('未找到块：%s', strrep(b, newline, ' ')); return
end
set_param(b, varargin{:});
fprintf('  set %s\n', strrep(b, newline, ' '));
end

function wire_prediction_clock(ctrl)
mux = [ctrl '/EXP_PredictionInput'];
if getSimulinkBlockHandle(mux) ~= -1, return; end
prediction = get_param([ctrl '/Target Vehicle Trajectory Predicter'], 'PortHandles');
clock = get_param([ctrl '/MPC_Clock'], 'PortHandles');
line = get_param(prediction.Inport(1), 'Line');
source = get_param(line, 'SrcPortHandle');
delete_line(line);
add_block('simulink/Signal Routing/Mux', mux, 'Inputs', '2');
ports = get_param(mux, 'PortHandles');
add_line(ctrl, source, ports.Inport(1), 'autorouting', 'on');
add_line(ctrl, clock.Outport(1), ports.Inport(2), 'autorouting', 'on');
add_line(ctrl, ports.Outport(1), prediction.Inport(1), 'autorouting', 'on');
end

function add_log(sys, srcPort, var, pos)
blk = [sys '/EXPLOG_' var];
if getSimulinkBlockHandle(blk) ~= -1
    lh = get_param(blk, 'LineHandles');
    if lh.Inport(1) ~= -1, delete_line(lh.Inport(1)); end
    delete_block(blk);
end
add_block('simulink/Sinks/To Workspace', blk, 'VariableName', ['lg_' var], ...
    'SaveFormat', 'Structure With Time', 'SampleTime', '-1', 'MaxDataPoints', 'inf', 'Position', pos);
ph = get_param(blk, 'PortHandles');
add_line(sys, srcPort, ph.Inport(1), 'autorouting', 'on');
end
