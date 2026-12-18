function mdl = exp_prepare_run(EXP)
%EXP_PREPARE_RUN 单次仿真前的全部初始化（exp_run_one / exp_probe_actor_state 共用）。
proj = exp_project_root();
cd(proj);
mdl = 'automatic_driving_cs';
model_file = fullfile(proj, [mdl '.slx']);

% 1) 清理上一轮仿真遗留的全局量与求解器 MEX（原 README：再次仿真前需重新初始化）
evalin('base', ['clear global vehicle_history_trajectory planning_road_init last_lane_id ' ...
    'is_first_time lane_is_changed lane_change_reach_1s semantic_control_seq last_action ' ...
    'behavior_planner surround_vehicle h1 h2 h3 h4 h5 h6 h7 h8 h9 h10 h11 h12 h13 h14 h15 h16 h17 h18 h19 h_risk']);
if bdIsLoaded(mdl) && ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    error('exp_prepare_run:running', '模型仍在运行，请先停止。');
end
if bdIsLoaded(mdl) && ~strcmpi(get_param(mdl, 'FileName'), model_file)
    error('exp_prepare_run:modelPath', '同名模型来自另一工程，请关闭后重试：%s', get_param(mdl, 'FileName'));
end
clear('acados_solver_sfunction_cbf_mpc_model');

% 2) 基础工作区：时域、约束边界、参考线
evalin('base', 'exp_init_workspace');

% 3) 控制器配置 → 约束边界与风险代价开关
[lbh, ubh, w] = exp_apply_controller_mode(EXP.controller);
EXP.ctl.w_scale = w;
assignin('base', 'lbh', lbh);  assignin('base', 'ubh', ubh);
assignin('base', 'lbh0', lbh); assignin('base', 'ubh0', ubh);

% 4) 随机种子与运行时全局量
rng(EXP.seed, 'twister');
exp_setup(EXP);

% 5) 模型
if ~bdIsLoaded(mdl), load_system(model_file); end
check_carsim_friction(proj, EXP.mu);
disable_prescan_viewer(proj);
bp = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', 'Behavior Planner');
assert(numel(bp) == 1, 'exp_prepare_run:planner', '未找到唯一的 Behavior Planner。');
ctrl = get_param(bp{1}, 'Parent');
block = [ctrl '/MPC_Clock'];
assert(strcmp(get_param(block, 'SampleTime'), '0.025'), ...
    'exp_prepare_run:sampleTime', '实验模型尚未应用 25 ms 补丁，请运行 exp_patch_model。');
if EXP.scenario.param_driven
    actor_blocks = find_system(mdl, 'LookUnderMasks', 'all', 'Name', 'EXP_ScenarioState');
    assert(numel(actor_blocks) == 3 && ~isempty(EXP.actor_layout), ...
        'exp_prepare_run:actorPatch', '参数场景需要三辆周车覆盖块及已确认的 actor_state_layout。');
end
pr = [ctrl '/plot_road'];
if getSimulinkBlockHandle(pr) ~= -1
    want = 'on'; if EXP.plot, want = 'off'; end
    if ~strcmp(get_param(pr, 'Commented'), want), set_param(pr, 'Commented', want); end
end
end

function check_carsim_friction(project_dir, requested_mu)
simfile = fileread(fullfile(project_dir, 'simfile.sim'));
input = regexp(simfile, '(?m)^INPUT[ \t]+([^\r\n]+)', 'tokens', 'once');
assert(~isempty(input) && isfile(strtrim(input{1})), 'exp_prepare_run:carsimInput', ...
    'simfile.sim 需要指向已展开的 CarSim 输入文件。');
parsfile = fileread(strtrim(input{1}));
mu = regexp(parsfile, '(?m)^MU_ROAD_CONSTANT[ \t]+([0-9.]+)', 'tokens');
values = cellfun(@(token) str2double(token{1}), mu);
assert(~isempty(values) && all(abs(values - requested_mu) < 1e-9), 'exp_prepare_run:friction', ...
    '该工况需要 CarSim 附着系数 %.2f，当前输入文件记录为 %s。', requested_mu, mat2str(values));
end
