function a = exp_actor(x0, y0, v0, varargin)
%EXP_ACTOR 场景周车规格。
%   x0 : 初始纵向位置，相对自车初始位置 m（中心距）
%   y0 : 初始横向位置 m（车道中心 -3.5 / 0 / +3.5）
%   v0 : 初始车速 m/s
%   可选：'len' 车长；'speed' [t_on v_target |a|; ...] 时间触发的速度变化；
%         'lc' 横向机动：struct(type,t0,d0,ttc0,t_min,y_to,vlat,delay)
%           type = 'none' | 'time'(t>=t0) | 'gap'(纵向中心距穿越 d0) | 'ttc'(碰撞时间<=ttc0)
%           vlat = 平均横向速度 m/s（五次多项式，峰值约 1.875 倍）；delay = 触发后的启动延迟 s（重复试验扰动）
a = struct('x0', x0, 'y0', y0, 'v0', v0, 'len', 5.0, 'speed', zeros(0,3), ...
           'lc', struct('type','none','t0',inf,'d0',nan,'ttc0',nan,'t_min',0,'y_to',y0,'vlat',0.5,'delay',0));
for k = 1:2:numel(varargin)
    if strcmp(varargin{k}, 'lc')
        f = fieldnames(varargin{k+1});
        for j = 1:numel(f), a.lc.(f{j}) = varargin{k+1}.(f{j}); end
    else
        a.(varargin{k}) = varargin{k+1};
    end
end
end
