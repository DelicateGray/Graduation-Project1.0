function [v, t] = exp_log_signal(sig, name, width, query)
%EXP_LOG_SIGNAL 读取日志信号，按需对齐到指定时刻的零阶保持值。
v = []; t = [];
if ~isfield(sig, name), return; end
s = sig.(name);
if ~isstruct(s) || ~isfield(s, 't') || ~isfield(s, 'v') || isempty(s.t) || ...
        ~isnumeric(s.t) || ~all(isfinite(s.t(:))) || ...
        size(s.v, 1) ~= numel(s.t) || size(s.v, 2) < width
    return
end
[t, last] = unique(s.t(:), 'last');
v = double(s.v(last, 1:width));
if nargin < 4, return; end
query = query(:);
if isscalar(t)
    v = repmat(v, numel(query), 1);
else
    v = interp1(t, v, min(max(query, t(1)), t(end)), 'previous');
end
t = query;
end
