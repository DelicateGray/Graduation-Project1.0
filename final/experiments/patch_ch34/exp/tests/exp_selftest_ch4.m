function exp_selftest_ch4()
%EXP_SELFTEST_CH4 核对第四章工况、预测时钟和刷新误差注入，独立于联合仿真。
C = exp_cases_ch4();
assert(isequal([sum([C.tier] == 1), sum([C.tier] == 2), sum([C.tier] == 3)], [90 246 36]));
assert(numel(unique(string({C.name}))) == numel(C));
S = C(strcmp({C.scenario_id}, 'CI-7') & [C.run_id] == 1);
assert(numel(unique([S.seed])) == 1);
assert(all(arrayfun(@(x) abs(x.scenario.parameters.nominal_ttc_s - 3.6) < 1e-9, S)));
assert(sum(contains({C.name}, 'mu0.5')) == 12 && sum(contains({C.name}, 'mu0.3')) == 12);
fprintf('[PASS] 第四章 372 个工况及各控制器配对种子\n');

global Reference EXP_RT EXP_LOG EXP_EGO
X = 0:0.1:100;
Reference = [X; zeros(3, numel(X))];
E = C(1);
E.scenario.actors(1).lc.t0 = 0.15;
E.scenario.actors(1).lc.t_min = 0;
E.scenario.actors(1).lc.delay = 0;
E.noise.hold = 0.4;
E.noise.delay = 0.2;

E.noise.type = 'none';
[base, samples] = replay(E);
assert(isequal(size(base), [61,6]));
assert(base(12,2) < 3.5);
assert(numel(samples) == 9);
E.noise.type = 'hold';
[held, samples] = replay(E);
assert(abs(held(12,2) - 3.5) < 1e-9);
assert(isequal(samples, [0;0.4]));
E.noise.type = 'delay';
[delayed, samples] = replay(E);
assert(abs(delayed(12,2) - 3.5) < 1e-9 && numel(samples) == 9);
fprintf('[PASS] 基准、延迟与刷新降采样在切入后产生预期的预测差异\n');

E.noise.type = 'iid';
E.noise.pos_std = 0.3;
exp_setup(E);
cur = actor_measurement(0);
A = prediction_provider([cur; 0]);
cur(1) = cur(1) + 1;
B = prediction_provider([cur; 0]);
assert(abs(B(1) - cur(1)) < 1e-9);
assert(isequal(A(7:end), B(7:end)));
assert(EXP_RT.pred_calls == 1 && EXP_RT.pred_time == 0 && numel(EXP_LOG.pred_t) == 1);
fprintf('[PASS] 同一时刻的重复调用不消耗随机数，第 0 节点使用当前实测位置\n');

    function [p2, update_times] = replay(cfg)
        exp_setup(cfg);
        for t = (0:16) * cfg.mpc.Ts
            EXP_EGO = [t, cfg.scenario.ego_x0 + cfg.v_des*t, 0, 0, cfg.v_des, 0, 0];
            output = prediction_provider([actor_measurement(t); t]);
            if abs(t - 0.2) < 1e-9
                p2 = reshape(output(307:end), 6, []).';
            end
        end
        update_times = EXP_LOG.pred_t;
    end
end

function cur = actor_measurement(t)
cur = zeros(12,1);
for i = 1:3
    st = scenario_actor_advance(i, t);
    cur(4*i-3:4*i) = [st.x; st.y; st.v; rad2deg(atan2(st.vy, st.v))];
end
end
