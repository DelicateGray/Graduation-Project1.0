function E = exp_manual_scene(case_name, varargin)
%EXP_MANUAL_SCENE 在当前场景工程中配置一次手动仿真。
%   exp_manual_scene() 列出当前场景可选工况。
%   exp_manual_scene('CH4_CI-7_full_run1') 配置工况并打开模型。
%   点击 Run，等待停止后执行 exp_manual_save。
proj = exp_project_root();
manual_root = fileparts(proj);
[~, manual_name] = fileparts(manual_root);
experiment_root = fileparts(manual_root);
manifest = fullfile(proj, 'native_scene.mat');
assert(strcmp(manual_name, 'manual_runs') && isfile(manifest), ...
    'exp_manual_scene:project', '请从 experiments\manual_runs 下已整理好的场景工程启动 MATLAB。');
data = load(manifest, 'N');
N = data.N;
if nargin == 0
    fprintf('场景 %s 可选工况\n', char(N.key));
    fprintf('  %s\n', string(N.case_names));
    E = [];
    return
end

parser = inputParser;
addParameter(parser, 'overwrite', false, @(value) islogical(value) && isscalar(value));
parse(parser, varargin{:});
case_name = string(case_name);
assert(isscalar(case_name) && ~ismissing(case_name) && ismember(case_name, string(N.case_names)), ...
    'exp_manual_scene:case', '所选工况与当前场景不匹配。运行 exp_manual_scene() 查看列表。');
cases = [exp_cases_ch3(), exp_cases_ch4()];
E = cases(strcmp({cases.name}, case_name));
assert(isscalar(E), 'exp_manual_scene:missingCase', '工况未登记：%s。', case_name);

assert(isfile(fullfile(proj, 'automatic_driving.pex')) && ...
       isfile(fullfile(proj, 'automatic_driving.pb')), ...
    'exp_manual_scene:build', '请在 PreScan 2206 中打开本场景 automatic_driving.pex 并生成对应的运行数据。');
assert(evalin('base', 'exist(''exp_manual_output'',''var'')') == 0, ...
    'exp_manual_scene:unsaved', '已有待保存的仿真输出，请先运行 exp_manual_save。');
E.log_dir = fullfile(experiment_root, 'logs', 'manual_native');
E.overwrite = parser.Results.overwrite;
log_file = fullfile(E.log_dir, [E.name '.mat']);
assert(E.overwrite || ~isfile(log_file), ...
    'exp_manual_scene:fileExists', '日志已存在：%s。归档后重试或传入 ''overwrite'', true。', log_file);
E.scenario.param_driven = false;                 % 周车由 PreScan 原生路径和速度配置驱动
E.execution_mode = 'manual_native';
if ~N.is_demo
    t = N.t(:);
    assert(numel(t) >= 2 && all(isfinite(t)) && all(diff(t) > 0) && ...
        t(1) <= 1e-9 && t(end) >= E.stop_time + E.pred.N * E.pred.dt - 1e-9 && ...
        isequal(size(N.x), [numel(t), 3], size(N.y), [numel(t), 3]) && ...
        all(isfinite(N.x(:))) && all(isfinite(N.y(:))) && ...
        numel(N.cutin_onset_s) == 3 && ~any(isnan(N.cutin_onset_s)) && numel(N.active) == 3, ...
        'exp_manual_scene:manifest', 'native_scene.mat 缺少可覆盖整个仿真和预测时域的周车轨迹。');
    N.t = t;
    N.active = reshape(logical(N.active), 1, []);
    N.cutin_onset_s = reshape(N.cutin_onset_s, 1, []);
    E.prediction = 'native_oracle';
end
E.native_scene = N;                            % 保存原生场景计划轨迹与固定切入时刻

global EXP
mdl = exp_prepare_run(E);
E = EXP;
set_param(mdl, 'StopTime', num2str(E.stop_time), ...
    'ReturnWorkspaceOutputs', 'on', 'ReturnWorkspaceOutputsName', 'exp_manual_output', ...
    'SaveTime', 'on', 'TimeSaveName', 'tout');
evalin('base', 'clear exp_manual_output');
assignin('base', 'exp_manual_pending', E);
open_system(mdl);
fprintf('已准备 %s。点击 Run，结束后执行 exp_manual_save。\n', E.name);
end
