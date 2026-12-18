function [obs_x_set_gcs,obs_y_set_gcs,obs_velocity_set_gcs,obs_heading_set_gcs] = ...
    fcn(host_x, host_y, host_heading_xy, obs_range, obs_theta, obs_velocity, obs_velocity_heading)
%gcs 全局坐标系global coordinate system
%该函数是感知模块，输出障碍物的位置，速度大小，速度方向与世界坐标系x轴的夹角
%输入：定位信息host_x,host_y,host_heading_xy 世界坐标系
%      障碍物在传感器坐标系下的极坐标range，theta
%      障碍物的速度大小 velocity
%      障碍物的速度方向与x轴的夹角 heading
%输出：障碍物在世界坐标系下的坐标 x y v v与x轴的夹角heading
%      注意输出的heading是障碍物的速度heading，不是障碍物的几何heading

%传感器最多输出32个障碍物信息，但是事先不知道有多少个障碍物，所以要做个缓冲

%输出初始化
obs_x_set_gcs = ones(32,1)*nan;
obs_y_set_gcs = ones(32,1)*nan;
obs_velocity_set_gcs = ones(32,1)*nan;
obs_heading_set_gcs = ones(32,1)*nan;
%传感器极坐标的角度顺时针为正，世界坐标是逆时针为正    
theta_transfer = -obs_theta* pi / 180;
%velocity的方向以北为0度，世界坐标是以东为0度。
heading_transfer = (-obs_velocity_heading + 90*ones(32,1)) * pi / 180;
%计算障碍物到传感器的x方向距离，y 方向距离
x_transfer = obs_range.* cos(theta_transfer + host_heading_xy);
y_transfer = obs_range.* sin(theta_transfer + host_heading_xy);

%计算障碍物的世界坐标
for i = 1:32
    if obs_range(i) ~= 0
        obs_x_set_gcs(i) = x_transfer(i) + host_x + 2.16*cos(host_heading_xy);
        obs_y_set_gcs(i) = y_transfer(i) + host_y + 2.16*sin(host_heading_xy);
        obs_heading_set_gcs(i) = heading_transfer(i);
        obs_velocity_set_gcs(i) = obs_velocity(i);
    end
end















