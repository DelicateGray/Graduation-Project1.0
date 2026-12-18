function R = planning_risk_eval(QX, QY, PX, PY, P)
%PLANNING_RISK_EVAL 规划域预测轨迹风险带（专利式(8)-(12)），在任意查询点求值。
%   QX, QY : 查询点（任意同形数组，世界坐标）
%   PX, PY : Np×nv 周车预测位置（按时间顺序，可含当前位置为第 1 行）；全零列视为无车
%   P      : EXP.prisk
%   与中期报告实现的区别：
%     (1) 到“有限预测中心线”的连续线段投影（端点截断），而非最近离散点；
%     (2) 幅值 a_base + q (s - S)^2，静止车与预测末端保持正风险；
%     (3) 宽度 max(b s + c, sigma_min)（直道平均曲率取 0）；
%     (4) 多车直接叠加，不做逐帧最大值归一化（P.normalize 由调用方处理）。
sz = size(QX);
qx = QX(:); qy = QY(:);
R = zeros(numel(qx), 1);
for i = 1:size(PX, 2)
    x = PX(:, i); y = PY(:, i);
    if all(x == 0 & y == 0) || any(~isfinite(x) | ~isfinite(y))
        continue
    end
    seg = hypot(diff(x), diff(y));
    keep = seg > 1e-6;                         % 零长度线段不参与投影
    sc = [0; cumsum(seg)];
    S = sc(end);
    if S < 1e-6 || ~any(keep)
        % 静止目标：点状风险核，s = 0，n = 到预测起点距离平方
        n = (qx - x(1)).^2 + (qy - y(1)).^2;
        s = zeros(size(qx));
        S = 0;
    else
        ax = x(1:end-1); ay = y(1:end-1);
        ex = diff(x); ey = diff(y); s0 = sc(1:end-1);
        ax = ax(keep); ay = ay(keep); ex = ex(keep); ey = ey(keep);
        s0 = s0(keep); L = seg(keep);
        tt = ((qx - ax.') .* ex.' + (qy - ay.') .* ey.') ./ (L.'.^2);   % m×K
        tt = min(max(tt, 0), 1);
        px = ax.' + tt .* ex.'; py = ay.' + tt .* ey.';
        d2 = (qx - px).^2 + (qy - py).^2;
        [n, k] = min(d2, [], 2);
        tk = tt(sub2ind(size(tt), (1:numel(qx)).', k));
        s = s0(k) + tk .* L(k);
    end
    A   = P.a_base + P.q .* (s - S).^2;
    sig = max(P.b .* s + P.c, P.sigma_min);
    R = R + A .* exp(-n ./ (2 .* sig.^2));
end
R = reshape(R, sz);
end
