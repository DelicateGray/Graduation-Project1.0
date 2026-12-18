function R = exp_run_one(EXP)
%EXP_RUN_ONE 运行一次 PreScan + CarSim + Simulink 联合仿真并保存日志。
%   EXP 由 exp_cases_ch3 / exp_cases_ch4 生成（或 exp_default_config 后手动修改）。
%   日志：<EXP.log_dir>\<EXP.name>.mat，变量 R：
%     R.EXP   本次配置          R.sig.lg_*  Simulink 记录信号（time, values）
%     R.log   m 函数内部日志    R.t_end     实际结束时刻（< stop_time 多为碰撞触发 Stop Simulation）
%     R.wall  墙钟耗时 s        R.error     异常信息（空 = 正常）
global EXP_LOG
EXP_LOG = [];
if ~isfolder(EXP.log_dir), mkdir(EXP.log_dir); end
outfile = fullfile(EXP.log_dir, [EXP.name '.mat']);
if isfile(outfile) && ~EXP.overwrite
    fprintf('[skip] %s 已存在\n', EXP.name); R = []; return
end
R = struct('EXP', EXP, 'sig', struct(), 'log', [], 't_end', nan, 'wall', nan, 'error', '');
t0 = tic;
try
    mdl = exp_prepare_run(EXP);
    in = Simulink.SimulationInput(mdl);
    in = in.setModelParameter('StopTime', num2str(EXP.stop_time), ...
        'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'on', 'TimeSaveName', 'tout');
    out = sim(in);
    names = out.who;
    for k = 1:numel(names)
        if startsWith(names{k}, 'lg_')
            v = out.get(names{k});
            if isstruct(v) && isfield(v, 'signals')
                vals = v.signals.values;
                if ndims(vals) == 3, vals = permute(vals, [3 1 2]); vals = reshape(vals, size(vals,1), []); end
                R.sig.(names{k}) = struct('t', v.time(:), 'v', double(vals));
            end
        end
    end
    tout = out.get('tout'); R.t_end = tout(end);
    required = {'lg_vehicle_status', 'lg_surround_vehicle_info', 'lg_xtraj', ...
        'lg_cpu', 'lg_status', 'lg_traj_params', 'lg_collision'};
    missing = setdiff(required, fieldnames(R.sig));
    assert(isempty(missing), 'exp_run_one:logs', '缺少仿真日志：%s', strjoin(missing, ', '));
catch ME
    R.error = getReport(ME, 'extended', 'hyperlinks', 'off');
    fprintf(2, '[error] %s\n%s\n', EXP.name, R.error);
end
R.log = EXP_LOG;
R.wall = toc(t0);
tempfile = [tempname(EXP.log_dir) '.mat'];
save(tempfile, 'R', '-v7.3');
[ok, msg] = movefile(tempfile, outfile, 'f');
assert(ok, 'exp_run_one:save', '无法保存日志 %s：%s', outfile, msg);
fprintf('[done] %s  t_end=%.2f s  wall=%.0f s\n', EXP.name, R.t_end, R.wall);
end
