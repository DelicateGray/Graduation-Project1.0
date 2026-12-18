function st = scenario_actor_advance(idx, t)
%SCENARIO_ACTOR_ADVANCE 把第 idx 辆场景周车推进到时刻 t（幂等；新仿真开始时自动重置）。
global EXP EXP_RT EXP_LOG
sp = EXP.scenario.actors(idx);
if isempty(EXP_RT.act) || numel(EXP_RT.act) < idx || isempty(EXP_RT.act(idx).t) || t < EXP_RT.act(idx).t - 1e-9
    st = struct('t', 0, 'x', EXP.scenario.ego_x0 + sp.x0, 'y', sp.y0, 'v', sp.v0, 'vy', 0, ...
                'trig', false, 't_trig', nan, 't_lc0', inf, 'y_from', sp.y0, 'T_lc', 1, 'dy', 0, ...
                'sgn0', sign(sp.x0 - sp.lc.d0 + (sp.x0 == sp.lc.d0)));
    if isempty(EXP_RT.act)
        EXP_RT.act = st;
    end
    EXP_RT.act(idx) = st;
end
st = EXP_RT.act(idx);
if t > st.t
    st = scenario_actor_dyn(st, sp, st.t, t, true);
    EXP_RT.act(idx) = st;
    if st.trig && isnan(EXP_LOG.actor_trigger(idx))
        EXP_LOG.actor_trigger(idx) = st.t_trig;
    end
end
end
