function [s,d,vs,vd] = Coordinate2FrenetConverter(ReferenceLine,x,y,fai,vx)

% 输入:
%   ReferenceLine: 参考曲线的二维点集 [x1, y1; x2, y2; ...; xn, yn]
%   x, y: 要转换的笛卡尔坐标点
%   fai: 要转换的横摆角
%   vx: 笛卡尔坐标系中的速度分量
%
% 输出:
%   s: 沿参考曲线的弧长参数
%   d: 到参考曲线的垂直距离
%   vs: Frenet 坐标系下沿切线方向的速度
%   vd: Frenet 坐标系下沿法线方向的速度
    
% 计算参考曲线的弧长
ds = sqrt(diff(ReferenceLine(:,1)).^2 + diff(ReferenceLine(:,2)).^2); % 两点之间的距离
s_path = [0; cumsum(ds)]; % 累积弧长
    
% 初始化最近点的索引
min_dist = inf;
min_index = 1;

% 找到与给定点 (x, y) 距离最近的参考曲线点
for i = 1:length(ReferenceLine)
    dist = sqrt((ReferenceLine(i,1) - x)^2 + (ReferenceLine(i,2) - y)^2);
    if dist < min_dist
        min_dist = dist;
        min_index = i;
    end
end

x_r=ReferenceLine(min_index,1);
y_r=ReferenceLine(min_index,2);
theta_r=ReferenceLine(min_index,3);
k_r=ReferenceLine(min_index,4);
% 计算最近点的 Frenet 坐标

delta_theta = fai-theta_r;
s = s_path(min_index); % 沿曲线的弧长
d=sign((y-y_r)*cos(theta_r)-(x-x_r)*sin(theta_r))*sqrt((x-x_r)^2+(y-y_r)^2);
one_kr_d = 1-k_r*d;

vd=vx*sin(delta_theta);
vs=vx*cos(delta_theta)/one_kr_d;

end

