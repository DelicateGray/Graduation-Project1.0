function [s, d] = ref_xy2sd(x, y)
%REF_XY2SD 世界坐标 -> Frenet(s,d)，以参考线段投影计算弧长和带符号横距。
%   x, y 可为任意同形数组；曲线的最近参考点按行分块查找。
global EXP_REF
sz = size(x); x = x(:); y = y(:);
RX = EXP_REF.X; RY = EXP_REF.Y; RS = EXP_REF.s;
n = numel(RS);
assert(n >= 2, 'ref_xy2sd:reference', '参考线至少需要两个点。');

% 直道可以直接投影，无须每个点计算整条参考线的距离。
line_length = hypot(RX(end) - RX(1), RY(end) - RY(1));
if line_length > 0
    tx = (RX(end) - RX(1)) / line_length;
    ty = (RY(end) - RY(1)) / line_length;
    dx = RX - RX(1); dy = RY - RY(1);
    along = dx .* tx + dy .* ty;
    if all(abs(dy .* tx - dx .* ty) < 1e-8) && all(diff(along) >= 0)
        x = x - RX(1); y = y - RY(1);
        s = reshape(min(max(x .* tx + y .* ty, 0), RS(end)), sz);
        d = reshape(y .* tx - x .* ty, sz);
        return
    end
end

s = zeros(size(x)); d = zeros(size(x));
blk = 200;
for b = 1:blk:numel(x)
    idx = b:min(b+blk-1, numel(x));
    qx = x(idx); qy = y(idx);
    D2 = (qx - RX.').^2 + (qy - RY.').^2;
    [~, k] = min(D2, [], 2);

    % 在等弧长采样的最近参考点两侧分别投影，取距离更近的线段。
    a = [max(k - 1, 1), min(k, n - 1)];
    ax = reshape(RX(a), size(a)); ay = reshape(RY(a), size(a));
    ex = reshape(RX(a + 1), size(a)) - ax;
    ey = reshape(RY(a + 1), size(a)) - ay;
    dx = qx - ax; dy = qy - ay;
    len = max(hypot(ex, ey), eps);
    u = min(max((dx .* ex + dy .* ey) ./ len.^2, 0), 1);
    px = dx - u .* ex; py = dy - u .* ey;
    [~, nearest] = min(px.^2 + py.^2, [], 2);
    j = sub2ind(size(a), (1:numel(idx)).', nearest);
    s(idx) = RS(a(j)) + u(j) .* (RS(a(j) + 1) - RS(a(j)));
    d(idx) = (dy(j) .* ex(j) - dx(j) .* ey(j)) ./ len(j);
end
s = reshape(s, sz); d = reshape(d, sz);
end
