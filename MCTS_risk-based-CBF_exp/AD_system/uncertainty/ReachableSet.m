%% 使用CORA工具对动态系统进行可达集分析，并计算系统的扰动可达集。
% 参考文献：Althoff M. An introduction to CORA 2015[C]//Proc. of the workshop 
% on applied verification for continuous and hybrid systems. 2015: 120–151.

global Predictive_Horizon
global Ts
global Reachable_Set
% system dynamics 
sys = linearSys(0,0,0);
% parameter
params.tFinal = 3;
params.R0 = zonotope(interval(0,0));
params.U = interval(-1,1);
params.W = interval(-1,1);
% reachability settings
options.timeStep = Ts;
options.zonotopeOrder = 10;
options.taylorTerms = 5;
% reachability analysis
R = reach(sys,params,options);

% plotOverTime(R);
time=R.timePoint.time();
set=R.timePoint.set();

for i=1:Predictive_Horizon+1
  res   = project(set{i},1);
  RI(i) = res.interval();
end

Reachable_Set(:,1)=RI.inf();
Reachable_Set(:,2)=RI.sup();







