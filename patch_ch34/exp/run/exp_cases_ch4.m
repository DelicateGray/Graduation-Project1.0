function C = exp_cases_ch4()
%EXP_CASES_CH4 第四章（风险感知 CBF-MPC，25 ms × 50）实验工况表。
%   上层为车道保持参考（planner = 'lane'），预测为场景真值（'oracle'，可注入误差），
%   以隔离长时域规划的影响，只考察短时域控制器对突发切入的响应。
%   切入网格：d0 切入启动时纵向中心距；dv = v_ego - v_cut（>0 逼近，原设计文档中 CI-7 “最危险”即逼近 20 km/h）；
%   vlat 平均横向速度（由原设计 0.3/0.8 调整为 0.5/1.0 m/s，更接近 highD 切入统计范围）。
%   tier 1 = 主对比；2 = 消融/误差注入/附着；3 = 参数敏感性
C = [];
R3 = 1:3;
CIg = [ ...  % d0  dv  vlat
    35   0  0.5;   % CI-1 基准
    20   0  0.5;   % CI-2 近距
    50   0  0.5;   % CI-3 远距
    35 -20  0.5;   % CI-4 快车切入（间距拉开）
    20 -20  0.5;   % CI-5 近距快车
    35  20  0.5;   % CI-6 慢车切入（逼近）
    20  20  0.5;   % CI-7 近距逼近（最危险）
    35   0  1.0;   % CI-8 快速横切
    20   0  1.0;   % CI-9 近距快速横切
    50  20  1.0];  % CI-10 远距逼近快速横切
ci = @(i, r) exp_scenario_lib('CI', struct('d0', CIg(i,1), 'dv', CIg(i,2), 'vlat', CIg(i,3)), r);
base = @(ctrl) struct('planner','lane', 'prediction','oracle', 'controller', ctrl, 'stop_time', 15);

%% 1) 主对比：本文 / 椭圆 CBF-MPC / 普通 MPC + 两项消融（10 工况 × 5 方法 × 3 次）
meth = {'full','ellipse','tracking','risk_cost_only','cbf_only'};
tierm = [1 1 1 2 2];
for i = 1:size(CIg,1)
    for m = 1:numel(meth)
        for r = R3
            o = base(meth{m}); o.scenario = ci(i, r);
            C = add(C, exp_make_case('CH4', sprintf('CI-%d', i), meth{m}, r, tierm(m), o));
        end
    end
end

%% 2) 附着系数（CarSim 中修改 μ，见指令文档 §6；此处只登记 μ 标签）
for mu = [0.5 0.3]
    for i = [1 7]
        for m = {'full','ellipse'}
            for r = R3
                o = base(m{1}); o.scenario = ci(i, r); o.mu = mu;
                C = add(C, exp_make_case('CH4', sprintf('CI-%d', i), sprintf('%s_mu%.2g', m{1}, mu), r, 2, o));
            end
        end
    end
end

%% 3) 预测误差注入（差异化关键实验）：CI-1 / CI-7 / CI-9 × 9 档 × {本文, 椭圆}
nz = { ...
    'iid0.1',   struct('type','iid','pos_std',0.1);
    'iid0.3',   struct('type','iid','pos_std',0.3);
    'iid0.5',   struct('type','iid','pos_std',0.5);
    'drift0.2', struct('type','drift','vel_std',0.2);
    'drift0.5', struct('type','drift','vel_std',0.5);
    'delay0.1', struct('type','delay','delay',0.1);
    'delay0.2', struct('type','delay','delay',0.2);
    'hold0.2',  struct('type','hold','hold',0.2);
    'hold0.4',  struct('type','hold','hold',0.4)};
for i = [1 7 9]
    for n = 1:size(nz,1)
        for m = {'full','ellipse'}
            for r = R3
                o = base(m{1}); o.scenario = ci(i, r); o.noise = nz{n,2};
                C = add(C, exp_make_case('CH4', sprintf('CI-%d', i), sprintf('%s_%s', m{1}, nz{n,1}), r, 2, o));
            end
        end
    end
end

%% 4) 参数敏感性：CI-7 上屏障衰减率 × 风险阈值
for g = [0.1 0.25 0.5 1.0]
    for th = [0.1 0.2 0.3]
        for r = R3
            o = base('full'); o.scenario = ci(7, r);
            o.ctl = struct('gamma_cbf', g, 'r_thr', th);
            C = add(C, exp_make_case('CH4', 'CI-7', sprintf('full_g%.2g_thr%.2g', g, th), r, 3, o));
        end
    end
end
end

function C = add(C, E)
if isempty(C), C = E; else, C(end+1) = E; end
end
