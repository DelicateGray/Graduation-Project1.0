function [T, G, issues] = exp_summarize(pattern, out_xlsx, log_dir)
%EXP_SUMMARIZE 汇总逐次运行指标、分组统计与日志问题。
%   成功率的分母为有有效指标的运行数。碰撞、越界和求解失败属于有效结果。
if nargin < 1, pattern = 'CH*'; end
if nargin < 2 || isempty(out_xlsx), out_xlsx = ''; end
D = exp_default_config();
if nargin < 3 || isempty(log_dir), log_dir = D.log_dir; end
files = dir(fullfile(log_dir, [char(pattern) '.mat']));
if isempty(files), error('exp_summarize:noLogs', '未找到日志 %s', pattern); end

rows = cell(numel(files),1);
issues = table(strings(0,1), strings(0,1), 'VariableNames', {'file','message'});
for k = 1:numel(files)
    try
        S = load(fullfile(files(k).folder, files(k).name), 'R');
        rows{k} = compute_metrics(S.R);
        if rows{k}.error, issues(end+1,:) = {string(files(k).name), rows{k}.error_message}; end
    catch ME
        issues(end+1,:) = {string(files(k).name), string(ME.message)};
        [~, name] = fileparts(files(k).name);
        tokens = regexp(name, '^(CH\d+)_(.+?)_(.+)_run(\d+)$', 'tokens', 'once');
        if ~isempty(tokens)
            % 文件不可读时，按文件名记录这次尝试及失败原因。
            E = D; E.name = name; E.chapter = tokens{1}; E.scenario_id = tokens{2};
            E.method = tokens{3}; E.run_id = str2double(tokens{4}); E.mu = nan;
            rows{k} = compute_metrics(struct('EXP', E, 'error', ME.message, 't_end', nan, 'wall', nan));
        end
        fprintf(2, '指标计算失败 %s: %s\n', files(k).name, ME.message);
    end
end
rows = rows(~cellfun(@isempty, rows));
if isempty(rows)
    T = table(); G = table();
    if strlength(out_xlsx) > 0, write_workbook(out_xlsx, T, G, issues); end
    return
end

% 补齐不同日志类型缺少的可选指标。
allf = {};
for k = 1:numel(rows), allf = union(allf, fieldnames(rows{k}), 'stable'); end
for k = 1:numel(rows)
    miss = setdiff(allf, fieldnames(rows{k}));
    for j = 1:numel(miss), rows{k}.(miss{j}) = nan; end
    rows{k} = orderfields(rows{k}, allf);
end
T = struct2table(vertcat(rows{:}));
num = varfun(@isnumeric, T, 'OutputFormat', 'uniform') | varfun(@islogical, T, 'OutputFormat', 'uniform');
nv = setdiff(T.Properties.VariableNames(num), {'run', 'metrics_valid'}, 'stable');
[g, G] = findgroups(T(:, {'chapter', 'scenario', 'method'}));
G.n = splitapply(@numel, T.run, g);
G.n_valid = splitapply(@sum, T.metrics_valid, g);
G.n_error = G.n - G.n_valid;
for k = 1:numel(nv)
    x = double(T.(nv{k}));
    if ~strcmp(nv{k}, 'error'), x(~T.metrics_valid) = nan; end
    G.([nv{k} '_mean']) = splitapply(@(v) mean(v, 'omitnan'), x, g);
    G.([nv{k} '_std']) = splitapply(@(v) std(v, 'omitnan'), x, g);
end

paper = {'min_gap_m', 'min_ttc_s', 'h_min', 'dx_m', 'v_end_kmh', 'delta_max_deg', 'ax_max', 'jerk_rms', ...
         'mpc_ms_mean', 'plan_ms_mean', 'plan_risk_exposure', 'risk_exposure', 'lane_changes'};
for k = 1:numel(paper)
    if ismember([paper{k} '_mean'], G.Properties.VariableNames)
        mu = G.([paper{k} '_mean']); sd = G.([paper{k} '_std']);
        pm = string(compose('%.3g±%.2g', mu, sd));
        pm(isnan(mu)) = missing;
        G.([paper{k} '_pm']) = pm;
    end
end
G.success_rate = splitapply(@sum, T.success & T.metrics_valid, g) ./ G.n_valid;
if strlength(out_xlsx) > 0, write_workbook(out_xlsx, T, G, issues); end
end

function write_workbook(out_xlsx, T, G, issues)
out_xlsx = char(out_xlsx);
out_dir = fileparts(out_xlsx);
if isempty(out_dir), out_dir = pwd; end
if ~isfolder(out_dir), mkdir(out_dir); end
tmp = [tempname(out_dir) '.xlsx'];
cleanup = onCleanup(@() remove_temporary_workbook(tmp)); %#ok<NASGU>
if width(T) > 0, writetable(T, tmp, 'Sheet', 'runs'); end
if width(G) > 0, writetable(G, tmp, 'Sheet', 'stats'); end
writetable(issues, tmp, 'Sheet', 'issues');
[ok, message] = movefile(tmp, out_xlsx, 'f');
if ~ok, error('exp_summarize:write', '%s', message); end
fprintf('已写入 %s（%d 次运行，%d 组，%d 条日志问题）\n', out_xlsx, height(T), height(G), height(issues));
end

function remove_temporary_workbook(tmp)
if isfile(tmp), delete(tmp); end
end
