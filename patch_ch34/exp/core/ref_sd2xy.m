function [x, y, fai, kap] = ref_sd2xy(s, d)
%REF_SD2XY Frenet(s,d) -> 世界坐标（参考线等弧长查表，向量化）。
global EXP_REF
i = round(s ./ EXP_REF.ds) + 1;
i = min(max(i, 1), EXP_REF.n);
fai = EXP_REF.F(i);
kap = EXP_REF.K(i);
x = EXP_REF.X(i) - d .* sin(fai);
y = EXP_REF.Y(i) + d .* cos(fai);
x = reshape(x, size(s)); y = reshape(y, size(s));
fai = reshape(fai, size(s)); kap = reshape(kap, size(s));
end
