function [PX, PY] = scenario_oracle_prediction(t, tau)
%SCENARIO_ORACLE_PREDICTION 场景真值预测：t + tau 时刻的周车位置（tau 列向量）。
%   只对已开始的横向机动给出真值；等待启动延迟的车辆在本次预测中保持车道。
%   因而误差注入实验的基准是“无误差的轨迹外推”，而非提前知晓切入意图。
global EXP
if ~EXP.scenario.param_driven
    error('scenario_oracle_prediction:gui', 'oracle 预测仅用于参数表驱动场景（EXP.scenario.param_driven = true）。');
end
nv = 3; PX = zeros(numel(tau), nv); PY = PX;
for i = 1:min(nv, numel(EXP.scenario.actors))
    st = scenario_actor_advance(i, t);
    if t < st.t_lc0, st.trig = false; end
    sp = EXP.scenario.actors(i);
    tp = t;
    for j = 1:numel(tau)
        st = scenario_actor_dyn(st, sp, tp, t + tau(j), false);
        tp = t + tau(j);
        PX(j,i) = st.x; PY(j,i) = st.y;
    end
end
end
