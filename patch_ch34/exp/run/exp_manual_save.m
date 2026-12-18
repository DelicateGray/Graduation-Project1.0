function [R, outfile] = exp_manual_save(error_message)
%EXP_MANUAL_SAVE 将一次手动仿真保存为现有指标程序可读取的日志。
%   点击运行并等待模型停止后执行 exp_manual_save。
%   若软件报错，可执行 exp_manual_save("错误信息") 记录这一轮。
if nargin < 1, error_message = ""; end
error_message = string(error_message);
assert(isscalar(error_message) && ~ismissing(error_message), ...
    'exp_manual_save:errorMessage', '错误信息须为单个字符串。');
assert(evalin('base', 'exist(''exp_manual_pending'',''var'')') == 1, ...
    'exp_manual_save:pending', '请先用 exp_manual_scene 选择并初始化工况。');
E = evalin('base', 'exp_manual_pending');
mdl = 'automatic_driving_cs';
if bdIsLoaded(mdl)
    assert(strcmp(get_param(mdl, 'SimulationStatus'), 'stopped'), ...
        'exp_manual_save:running', '请在仿真停止后保存。');
end

global EXP_LOG
R = struct('EXP', E, 'sig', struct(), 'log', EXP_LOG, ...
    't_end', nan, 'wall', nan, 'error', char(error_message));
has_output = evalin('base', 'exist(''exp_manual_output'',''var'')') == 1;
if has_output
    out = evalin('base', 'exp_manual_output');
    assert(isa(out, 'Simulink.SimulationOutput'), ...
        'exp_manual_save:outputType', '工作区变量 exp_manual_output 须为仿真输出对象。');
    names = who(out);
    logged_ids = find(startsWith(names, 'lg_'));
    for k = logged_ids(:).'
        name = names{k};
        logged = out.get(name);
        if ~isstruct(logged) || ~isfield(logged, 'signals') || ~isfield(logged, 'time')
            continue
        end
        values = logged.signals.values;
        if ndims(values) == 3
            values = permute(values, [3 1 2]);
            values = reshape(values, size(values,1), []);
        end
        R.sig.(name) = struct('t', logged.time(:), 'v', double(values));
    end
    if ismember('tout', names)
        tout = out.get('tout');
        if ~isempty(tout), R.t_end = tout(end); end
    end
    timing = out.SimulationMetadata.TimingInfo;
    elapsed = timing.TotalElapsedWallTime;
    if isnumeric(elapsed) && isscalar(elapsed), R.wall = elapsed; end
end

if isempty(R.error)
    assert(has_output, 'exp_manual_save:noOutput', ...
        '未找到本次仿真输出，请先运行模型。软件错误可用 exp_manual_save("错误信息") 记录。');
    required = {'lg_vehicle_status', 'lg_surround_vehicle_info', 'lg_xtraj', ...
        'lg_cpu', 'lg_status', 'lg_traj_params', 'lg_collision'};
    missing = setdiff(required, fieldnames(R.sig));
    assert(isempty(missing), 'exp_manual_save:logs', '缺少仿真日志：%s', strjoin(missing, ', '));
    assert(isfinite(R.t_end), 'exp_manual_save:noTime', '缺少有效的仿真终止时刻。');
    collision = any(isfinite(R.sig.lg_collision.v(:)) & R.sig.lg_collision.v(:) ~= 0);
    if R.t_end < E.stop_time - 0.1 && ~collision
        R.error = sprintf('提前结束，未检测到碰撞信号（%.3f s / %.3f s）。', R.t_end, E.stop_time);
    end
end

if ~isfolder(E.log_dir), mkdir(E.log_dir); end
outfile = fullfile(E.log_dir, [E.name '.mat']);
assert(E.overwrite || ~isfile(outfile), ...
    'exp_manual_save:fileExists', '日志已存在：%s。请归档后重试或在选工况时明确允许覆盖。', outfile);
temporary = [tempname(E.log_dir) '.mat'];
cleanup = onCleanup(@() remove_temporary_log(temporary)); %#ok<NASGU>
save(temporary, 'R', '-v7.3');
[ok, message] = movefile(temporary, outfile, 'f');
assert(ok, 'exp_manual_save:write', '无法保存 %s：%s', outfile, message);
evalin('base', 'clear exp_manual_pending exp_manual_output');
fprintf('已保存 %s，终止时刻 %.3f s。\n', outfile, R.t_end);
end

function remove_temporary_log(filename)
if isfile(filename), delete(filename); end
end
