function st = scenario_actor_dyn(st, sp, t0, t1, allow_trigger)
%SCENARIO_ACTOR_DYN 场景周车运动学推进（纵向分段加减速 + 事件触发的五次多项式横向机动）。
%   st : 运行时状态 x y v vy trig t_lc0 y_from T_lc dy sgn0（由 scenario_actor_init 生成）
%   sp : 周车规格（见 exp_scenario_lib）
%   allow_trigger=false 时不评估新触发（oracle 预测用：只对已开始的机动给出真值）
global EXP EXP_EGO
if t1 <= t0, return; end
h = 0.005;
n = max(1, ceil((t1 - t0) / h - 1e-9)); h = (t1 - t0) / n;
t = t0;
for k = 1:n
    t = t + h;
    % 纵向：按速度事件逐段趋近目标速度
    vt = sp.v0; aa = 0;
    for e = 1:size(sp.speed,1)
        if t >= sp.speed(e,1), vt = sp.speed(e,2); aa = sp.speed(e,3); end
    end
    if aa > 0
        st.v = st.v + max(-aa*h, min(aa*h, vt - st.v));
    end
    st.x = st.x + st.v * h;
    % 横向：触发判定
    if ~st.trig && allow_trigger && ~strcmpi(sp.lc.type, 'none') && t >= sp.lc.t_min
        ex = EXP_EGO(2) + EXP_EGO(5) * (t - EXP_EGO(1));      % 自车纵向位置（25 ms 更新，线性外推）
        gap = st.x - ex;
        switch lower(sp.lc.type)
            case 'time', fire = t >= sp.lc.t0;
            case 'gap',  fire = (gap - sp.lc.d0) * st.sgn0 <= 0;
            case 'ttc'
                clos = EXP_EGO(5) - st.v;
                gb = gap - (EXP.dims.ego(1) + sp.len) / 2;
                fire = clos > 0.1 && gb / clos <= sp.lc.ttc0;
            otherwise, fire = false;
        end
        if fire
            st.trig = true; st.t_trig = t;
            st.t_lc0 = t + sp.lc.delay;
            st.y_from = st.y; st.dy = sp.lc.y_to - st.y;
            st.T_lc = max(abs(st.dy) / sp.lc.vlat, 0.5);
        end
    end
    if st.trig && t >= st.t_lc0
        r = min((t - st.t_lc0) / st.T_lc, 1);
        st.y  = st.y_from + st.dy * (10*r^3 - 15*r^4 + 6*r^5);
        st.vy = (r < 1) * st.dy / st.T_lc * (30*r^2 - 60*r^3 + 30*r^4);
    else
        st.vy = 0;
    end
end
st.t = t1;
end
