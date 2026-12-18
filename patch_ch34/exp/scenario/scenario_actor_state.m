function y = scenario_actor_state(u)
%SCENARIO_ACTOR_STATE 周车 STATE 覆盖块（插入在各周车子系统 Path 与 STATE_*_rc 之间）。
%   u = [actor_idx; t; Path 原始输出向量]
%   EXP.scenario.param_driven = false 时原样透传 Path 输出（保留 PreScan GUI 原场景，混合方案 C）。
%   EXP.actor_layout 由 exp_probe_actor_state 确定 Path 输出向量各分量含义：
%     .x .y .yaw .vx .vy .v（分量索引，0 表示不存在），.yaw_scale（rad→该分量单位），.vel_frame('world'|'body')
global EXP
idx = round(u(1)); t = u(2); y = u(3:end);
if isempty(EXP) || ~EXP.scenario.param_driven || idx > numel(EXP.scenario.actors)
    return
end
st = scenario_actor_advance(idx, t);
L = EXP.actor_layout;
yaw = atan2(st.vy, max(st.v, 0.1));
y(L.x) = st.x; y(L.y) = st.y;
if L.yaw > 0, y(L.yaw) = yaw * L.yaw_scale; end
if strcmpi(L.vel_frame, 'body')
    vxo = hypot(st.v, st.vy); vyo = 0;
else
    vxo = st.v; vyo = st.vy;
end
if L.vx > 0, y(L.vx) = vxo; end
if L.vy > 0, y(L.vy) = vyo; end
if L.v  > 0, y(L.v)  = hypot(st.v, st.vy); end
end
