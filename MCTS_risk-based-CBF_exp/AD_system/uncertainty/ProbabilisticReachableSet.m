%% 计算动态系统扰动在每一个预测时域的均值和方差，利用切比雪夫边界计算扰动动态系统的概率可达集。
% 参考文献：
% Hewing L, Zeilinger M N. Stochastic model predictive control for 
% linear systems using probabilistic reachable sets[C]//2018 IEEE Conference 
% on Decision and Control (CDC). IEEE, 2018: 5182-5188.

global Predictive_Horizon
global Ts
global ProbabilisticReachable_Set

%初始时刻的扰动均值和方差
e_initial_mean=0;
e_initial_var=0;

for i=1:Predictive_Horizon+1
    w_mean(i) = 0;
    w_var(i)  = 4;
end

for i=1:Predictive_Horizon+1
    if i==1
        e_mean(i)=e_initial_mean;
        e_var(i)=e_initial_var;
    else
        e_mean(i)=e_mean(i-1)+Ts*w_mean(i);
        e_var(i)=e_var(i-1)+Ts*w_var(i)*Ts;
    end
end

%%切比雪夫边界计算扰动动态系统的概率可达集
for i=1:Predictive_Horizon+1
    upper_bound(i)=e_mean(i)+1.96*e_var(i);
    lower_bound(i)=e_mean(i)-1.96*e_var(i);
end

ProbabilisticReachable_Set(:,1)=upper_bound();
ProbabilisticReachable_Set(:,2)=lower_bound();







