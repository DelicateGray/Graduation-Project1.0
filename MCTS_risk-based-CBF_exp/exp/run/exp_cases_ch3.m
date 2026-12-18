function C = exp_cases_ch3()
%EXP_CASES_CH3 第三章（预测轨迹风险场 + MCTS 长时域规划）实验工况表。
%   下层统一为普通轨迹跟踪 MPC（controller = 'tracking'），周车预测统一为场景真值（'oracle'），
%   以隔离预测误差与控制域风险的影响，只考察长时域规划本身。
%   tier 1 = 必做（主对比表）；2 = 消融；3 = 可选 / GUI 演示
C = [];
R3 = 1:3;                               % 重复次数
scen = { ...
    'S1-medium', 'S1', struct('density','medium'), 25;
    'S1-dense',  'S1', struct('density','dense'),  25;
    'S2-thw1.5', 'S2', struct('thw',1.5),          20;
    'S2-thw2.5', 'S2', struct('thw',2.5),          20;
    'S3-none',   'S3', struct('rear_dv',NaN),      20;
    'S3-rear10', 'S3', struct('rear_dv',10),       20;
    'S3-rear20', 'S3', struct('rear_dv',20),       20;
    'S4-ttc2',   'S4', struct('ttc0',2),           20;
    'S4-ttc3',   'S4', struct('ttc0',3),           20;
    'S4-ttc4',   'S4', struct('ttc0',4),           20};

% 主对比：MCTS（本文）/ DP（中期报告方法）/ MCTS 去风险回报
meth = { ...
    'MCTS',       struct('planner','mcts');
    'DP',         struct('planner','dp');
    'MCTSnoRisk', struct('planner','mcts','mcts',struct('use_risk',false))};
for i = 1:size(scen,1)
    for m = 1:size(meth,1)
        for r = R3
            o = meth{m,2};
            o.controller = 'tracking'; o.prediction = 'oracle';
            o.scenario = exp_scenario_lib(scen{i,2}, scen{i,3}, r);
            o.stop_time = scen{i,4};
            C = add(C, exp_make_case('CH3', scen{i,1}, meth{m,1}, r, 1, o));
        end
    end
end

% 消融与敏感性（代表场景 S1-dense、S4-ttc3）
abl = { ...
    'MCTSnoComf',  struct('planner','mcts','mcts',struct('use_comfort',false));
    'MCTSlinear',  struct('planner','mcts','mcts',struct('shaping','linear'));
    'MCTSnormMax', struct('planner','mcts','prisk',struct('normalize','max'));
    'MCTSit50',    struct('planner','mcts','mcts',struct('iterations',50));
    'MCTSit100',   struct('planner','mcts','mcts',struct('iterations',100));
    'MCTSit300',   struct('planner','mcts','mcts',struct('iterations',300))};
rep = find(ismember(scen(:,1), {'S1-dense','S4-ttc3'}));
for i = rep.'
    for m = 1:size(abl,1)
        for r = R3
            o = abl{m,2};
            o.controller = 'tracking'; o.prediction = 'oracle';
            o.scenario = exp_scenario_lib(scen{i,2}, scen{i,3}, r);
            o.stop_time = scen{i,4};
            C = add(C, exp_make_case('CH3', scen{i,1}, abl{m,1}, r, 2, o));
        end
    end
end

% GUI 原场景演示（保留 PreScan 原 Path/SpeedProfile 与通用 LSTM 预测，用于关键帧图）
for m = {'MCTS','DP'}
    o = struct('planner', lower(m{1}), 'controller','tracking', 'prediction','lstm', 'stop_time', 33, 'plot', true);
    C = add(C, exp_make_case('CH3', 'DEMO-GUI', m{1}, 1, 3, o));
end
end

function C = add(C, E)
if isempty(C), C = E; else, C(end+1) = E; end
end
