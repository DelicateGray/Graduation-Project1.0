function check_existing_data(dataDir)
%CHECK_EXISTING_DATA 列出已有仿真数据 .mat 的变量名/类型/尺寸
% 用途: 补全 load_one_run.m 前, 先看清 mbxruntime 实际保存了哪些变量。
% 用法: 在 MATLAB 里运行
%   check_existing_data(fullfile(pwd, 'work', 'mat_logs'))
% 把打印结果发给智能体, 即可完成日志适配。
if nargin < 1
    dataDir = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..', 'work', 'mat_logs');
end
d = dir(fullfile(dataDir, '*.mat'));
if isempty(d), fprintf('目录 %s 下没有 .mat 文件\n', dataDir); return; end
for i = 1:numel(d)
    fprintf('--- %s ---\n', d(i).name);
    S = load(fullfile(dataDir, d(i).name));
    fn = fieldnames(S);
    for k = 1:numel(fn)
        v = S.(fn{k});
        fprintf('  %-24s %-12s %s\n', fn{k}, class(v), mat2str(size(v)));
    end
end
end
