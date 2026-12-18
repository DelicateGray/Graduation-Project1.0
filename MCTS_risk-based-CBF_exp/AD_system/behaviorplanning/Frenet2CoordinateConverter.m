function [Coordinate_trajectory] = Frenet2CoordinateConverter(reference_line,frenet_trajectory)
%COORDINATEFRENETCONVERTER 此处显示有关此函数的摘要
%   此处显示详细说明
global x_ref_func
global y_ref_func
global fai_ref_func;
global kappa_ref_func;



% 计算参考曲线的弧长
ds = sqrt(diff(reference_line(:,1)).^2 + diff(reference_line(:,2)).^2); % 两点之间的距离
s_path = [0; cumsum(ds)]; % 累积弧长

reference_line_with_s=[reference_line,s_path];

trajectory_num=size(frenet_trajectory);
trajectory_num=trajectory_num(2);

for i=1:trajectory_num
    x_r(i)=full(x_ref_func(frenet_trajectory(i).s));
    y_r(i)=full(y_ref_func(frenet_trajectory(i).s));
    theta_r(i)=full(fai_ref_func(frenet_trajectory(i).s));
    kappa_r(i)=full(kappa_ref_func(frenet_trajectory(i).s));
end

trajectory_x=zeros(1,trajectory_num);
trajectory_y=zeros(1,trajectory_num);
trajectory_fai=zeros(1,trajectory_num);
trajectory_vx=zeros(1,trajectory_num);


for i=1:trajectory_num
    [trajectory_x(i),trajectory_y(i)] = ...
                        frenet2Cartesian(frenet_trajectory(i).s,frenet_trajectory(i).d,...
                                                    x_r(i),y_r(i),theta_r(i),kappa_r(i));
    trajectory_fai(i)=frenet_trajectory(i).fai;
    trajectory_vx(i)=frenet_trajectory(i).vx;
end

Coordinate_trajectory=[trajectory_x;trajectory_y;trajectory_fai;trajectory_vx]';

end



function [x,y]=frenet2Cartesian(s,d,x_r,y_r,theta_r,k_r)
    x=x_r-d*sin(theta_r);
    y=y_r+d*cos(theta_r);
end

