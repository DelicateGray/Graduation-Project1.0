function exp_run_batch(cases, varargin)
%EXP_RUN_BATCH 批量运行（可中断续跑：已存在的日志自动跳过）。
%   exp_run_batch(exp_cases_ch4(), 'tier', 1)          只跑一级（必做）工况
%   exp_run_batch(exp_cases_ch3(), 'tier', [1 2])
%   exp_run_batch(cases, 'filter', 'CI-7')             名称包含 CI-7 的工况
%   exp_run_batch(cases, 'dry', true)                  只列出将运行的工况
p = inputParser;
addParameter(p, 'tier', [1 2 3]);
addParameter(p, 'filter', '');
addParameter(p, 'dry', false);
addParameter(p, 'max', inf, @(x) isscalar(x) && x >= 0 && (isinf(x) || x == fix(x)));
parse(p, varargin{:});
opt = p.Results;
sel = cases(ismember([cases.tier], opt.tier));
if ~isempty(opt.filter), sel = sel(contains({sel.name}, opt.filter)); end
sel = sel(1:min(numel(sel), opt.max));
fprintf('共 %d 个工况\n', numel(sel));
if opt.dry
    for k = 1:numel(sel), fprintf('  %s\n', sel(k).name); end
    return
end
if isempty(sel), return; end
logf = fullfile(sel(1).log_dir, 'batch_log.csv');
for k = 1:numel(sel)
    fprintf('==== [%d/%d] %s ====\n', k, numel(sel), sel(k).name);
    R = exp_run_one(sel(k));
    if ~isempty(R)
        fid = fopen(logf, 'a');
        assert(fid >= 0, 'exp_run_batch:log', '无法写入 %s', logf);
        fprintf(fid, '%s,%s,%.3f,%.1f,%d\n', datestr(now, 'yyyy-mm-dd HH:MM:SS'), sel(k).name, R.t_end, R.wall, ~isempty(R.error));
        fclose(fid);
        if ~isempty(R.error)
            error('exp_run_batch:caseFailed', '工况 %s 运行出错，已保存诊断日志，批量暂停。', R.EXP.name);
        end
    end
end
end
