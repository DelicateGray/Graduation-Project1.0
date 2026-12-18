import casadi.*
global Predictive_Horizon
global Reference;
global referencepath;
global fai_ref_func;
global kappa_ref_func;
global x_ref_func
global y_ref_func

referencepath=load("straight_road_reference.mat");
referencepath=referencepath.MicrosoftExcel1;
%referencepath=load("referencepath.mat");
%referencepath=referencepath.num;
Predictive_Horizon = 50;
dl     = 0.1;   %参考轨迹最小距离间隔
Y_bias = 0;  %参考轨迹为右侧中间
X=referencepath(:,1);
Y=referencepath(:,2);
distances = cumsum([0;sqrt(diff(X).^2 + diff(Y).^2)]);
numPoints=distances(end)/dl;
evenDistances = linspace(0, distances(end), numPoints);

evenlySpacedX = interp1(distances, X, evenDistances, 'spline');
evenlySpacedY = interp1(distances, Y, evenDistances, 'spline');
evenlySpacedY = evenlySpacedY-Y_bias;
% scatter(X,Y);
% hold on;
% scatter(evenlySpacedX,evenlySpacedY);
refInt = [evenlySpacedX; evenlySpacedY];
[evenlyheading,evenlykappa]=calc_heading_kappa(evenlySpacedX,evenlySpacedY);
for i=2:numPoints
    if abs(evenlyheading(i)-evenlyheading(i-1))>pi
        evenlyheading(i)=evenlyheading(i)-2*pi;
    end
end

for i=2:numPoints
    if abs(evenlyheading(i)-evenlyheading(i-1))>pi
        evenlyheading(i)=evenlyheading(i)-2*pi;
    end
end
Reference=[evenlySpacedX;evenlySpacedY;evenlyheading;evenlykappa];

%% 生成参考线横摆角和曲率关于s的插值函数
Reference_line=Reference';
ds = sqrt(diff(Reference_line(:,1)).^2 + diff(Reference_line(:,2)).^2); % 两点之间的距离
s_path = [0; cumsum(ds)]; % 累积弧长
x_ref=Reference_line(:,1);
y_ref=Reference_line(:,2);
fai_ref=Reference_line(:,3);
kappa_ref=Reference_line(:,4);


x_ref_func = casadi.interpolant('x_ref','linear',{s_path'},x_ref');
y_ref_func = casadi.interpolant('y_ref','linear',{s_path'},y_ref');
fai_ref_func = casadi.interpolant('fai_ref','linear',{s_path'},fai_ref');
kappa_ref_func = casadi.interpolant('kappa_ref','linear',{s_path'},kappa_ref');

%% 生成障碍物轨迹
%obs_traj_gen;



