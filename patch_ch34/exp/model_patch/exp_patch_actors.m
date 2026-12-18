function exp_patch_actors()
%EXP_PATCH_ACTORS 在 3 辆 PreScan 周车子系统的 Path → STATE_*_rc 之间插入场景状态覆盖块。
%   插入后：EXP.scenario.param_driven = false 时原样透传（GUI 原场景可继续使用），
%           = true 时由 scenario_actor_state 按参数表给出周车位姿与速度。
%   依赖 exp\config\actor_state_layout.mat（exp_probe_actor_state 生成，且已人工确认）。
%   注意：之后若在 PreScan GUI 中 Build/Regenerate 实验，本修改可能被覆盖，需重新运行本函数。
proj = exp_project_root(); cd(proj); mdl = 'automatic_driving_cs';
[~, project_name] = fileparts(proj);
assert(endsWith(project_name, '_exp'), '只允许修改 *_exp 副本：%s', proj);
S = load(fullfile(proj, 'exp', 'config', 'actor_state_layout.mat'));
W = S.layout.width;
actors = {'Audi_A8_Sedan_1', 'Lexus_LS_600h_F_Sport_1', 'Volvo_XC60_1'};
f = fullfile(proj, [mdl '.slx']); bak = [f '.bak_before_actor_patch'];
if ~bdIsLoaded(mdl), load_system(f); end
assert(strcmpi(get_param(mdl, 'FileName'), f), '当前已加载同名原模型，请关闭后重试。');
if ~isfile(bak), copyfile(f, bak); end
for i = 1:3
    sys = [mdl '/' actors{i}];
    if getSimulinkBlockHandle([sys '/EXP_ScenarioState']) ~= -1
        fprintf('%s 已打过补丁，跳过\n', actors{i}); continue
    end
    rc = find_system(sys, 'SearchDepth', 1, 'BlockType', 'RateTransition');
    assert(numel(rc) == 1, '%s 中 RateTransition 数量 = %d', actors{i}, numel(rc));
    rcn = get_param(rc{1}, 'Name');
    ph = get_param([sys '/Path'], 'PortHandles');
    ln = get_param(ph.Outport(1), 'Line');
    dst = get_param(ln, 'DstBlockHandle');
    assert(numel(dst) == 1 && strcmp(get_param(dst, 'Name'), rcn), 'Path 输出不只连接 %s，请人工处理', rcn);
    delete_line(ln);
    pos = get_param([sys '/Path'], 'Position');
    add_block('simulink/Sources/Constant', [sys '/EXP_ActorIdx'], 'Value', num2str(i), 'Position', pos + [0 -120 0 -120]);
    % 离散时钟，与 PreScan 周车基础步长 1 ms 一致（避免解释型函数在 ode5 微步中被重复调用）
    add_block('simulink/Sources/Digital Clock', [sys '/EXP_Clock'], 'SampleTime', '1/1000', 'Position', pos + [0 -70 0 -70]);
    add_block('simulink/Signal Routing/Mux', [sys '/EXP_Mux'], 'Inputs', '3', ...
        'Position', [pos(3)+60 pos(2)-100 pos(3)+65 pos(4)]);
    add_block('simulink/User-Defined Functions/Interpreted MATLAB Function', [sys '/EXP_ScenarioState'], ...
        'MATLABFcn', 'scenario_actor_state', 'OutputDimensions', num2str(W), 'SampleTime', '-1', ...
        'Position', pos + [220 -60 300 0]);
    add_line(sys, 'EXP_ActorIdx/1', 'EXP_Mux/1', 'autorouting', 'on');
    add_line(sys, 'EXP_Clock/1',    'EXP_Mux/2', 'autorouting', 'on');
    add_line(sys, 'Path/1',         'EXP_Mux/3', 'autorouting', 'on');
    add_line(sys, 'EXP_Mux/1', 'EXP_ScenarioState/1', 'autorouting', 'on');
    add_line(sys, 'EXP_ScenarioState/1', [rcn '/1'], 'autorouting', 'on');
    fprintf('已修改 %s\n', actors{i});
end
save_system(mdl);
end
