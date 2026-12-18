function out = prediction_provider(vehicleinput)
%PREDICTION_PROVIDER 周车预测统一入口（替换 "Target Vehicle Trajectory Predicter" 中的 vehicletrajectorypredictor）。
%   本块以 MPC 周期 25 ms 执行；预测源每 50 ms 刷新一次（保持 LSTM 历史缓存仍为 50 ms 间隔）。
%   输入 : 周车 [x y vx heading_deg] × 3，可在第 13 维附加仿真时钟
%   输出 : 672×1 = [P1(306); P2(366)]（维度与原函数相同）
%     P1 : 控制域，51 个 MPC 节点（t_now + k*25 ms，k=0..50）按专利式(7)时间线性插值
%     P2 : 规划域，61 点（t_pred + j*50 ms，j=1..61）
%   EXP.prediction : 'lstm' | 'cv' | 'oracle' | 'native_oracle' | 'net'
%   EXP.noise      : 预测误差注入（只作用于预测，不作用于当前测量位置）
global EXP EXP_RT EXP_LOG
nv = 3; Np = EXP.pred.N; dtp = EXP.pred.dt; Ts = EXP.mpc.Ts; Nm = EXP.mpc.N;
vin = vehicleinput(:);
if numel(vin) == 4*nv
    k = EXP_RT.pred_calls;
    t = k * Ts;
else
    assert(numel(vin) == 4*nv+1 && isfinite(vin(end)), ...
        'prediction_provider:input', '输入须为 12 维车辆状态或附时钟的 13 维向量。');
    t = vin(end);
    k = round(t / Ts);
    vin = vin(1:4*nv);
end
same_step = abs(t - EXP_RT.pred_time) < 1e-9;
EXP_RT.pred_calls = k + 1;
EXP_RT.pred_time = t;
cur = reshape(vin(1:4*nv), 4, nv).';            % nv×4
active = any(cur ~= 0, 2).';
ratio = max(1, round(dtp / Ts));

% CV 历史（每次调用都记录）
if same_step
    EXP_RT.cv_hist(end,:) = [t reshape(cur(:,1:2).', 1, [])];
else
    EXP_RT.cv_hist(end+1,:) = [t reshape(cur(:,1:2).', 1, [])];
end
EXP_RT.cv_hist(EXP_RT.cv_hist(:,1) < t - 0.5, :) = [];

if (~same_step && mod(k, ratio) == 0) || isempty(EXP_RT.PX)
    tau = dtp * (1:Np).';
    held = EXP_RT.hold_prediction;
    hold_mode = strcmpi(EXP.noise.type, 'hold');
    if hold_mode && ~isempty(held) && t - held.t < EXP.noise.hold - 1e-9
        [PX, PY] = shift_prediction(held, t, tau);
    else
        tc = tic;
        switch lower(EXP.prediction)
            case 'lstm'
                o = vehicletrajectorypredictor(vin);
                M = reshape(o(6*51+1:6*51+6*Np), 2*nv, Np).';
                PX = M(:,1:2:end); PY = M(:,2:2:end);
            case 'cv'
                [PX, PY] = cv_predict(cur, t);
            case 'oracle'
                [PX, PY] = scenario_oracle_prediction(t, tau);
            case 'native_oracle'
                [PX, PY] = scenario_native_prediction(cur, t, tau, EXP.native_scene);
            case 'net'
                [PX, PY] = pred_net_client(vin, t);   % 第五章：第二章网络（UDP-HIL / ORT）
            otherwise
                error('prediction_provider:mode', '未知预测源 %s', EXP.prediction);
        end
        if hold_mode
            EXP_RT.hold_prediction = struct('t',t, 'PX',PX, 'PY',PY, 'cur',cur(:,1:2));
        else
            [PX, PY] = apply_noise(PX, PY, cur, t);
        end
        EXP_LOG.pred_t(end+1,1) = t;
        EXP_LOG.pred_cpu(end+1,1) = toc(tc);
    end
    PX(:, ~active) = 0; PY(:, ~active) = 0;
    EXP_RT.PX = PX; EXP_RT.PY = PY; EXP_RT.P2_time = t; EXP_RT.P2_cur = cur(:,1:2);
end

% 控制域时间对齐：节点绝对时刻相对预测时刻的偏移
PX = EXP_RT.PX; PY = EXP_RT.PY; c0 = EXP_RT.P2_cur;
tq = (t - EXP_RT.P2_time) + (0:Nm).' * Ts;
tg = [0; dtp * (1:Np).'];
PM = zeros(Nm + 1, 2*nv);
for i = 1:nv
    if active(i)
        PM(:, 2*i-1) = interp1(tg, [c0(i,1); PX(:,i)], tq, 'linear', 'extrap');
        PM(:, 2*i)   = interp1(tg, [c0(i,2); PY(:,i)], tq, 'linear', 'extrap');
        PM(1, 2*i-1:2*i) = cur(i,1:2);
    end
end
P1 = reshape(PM.', [], 1);
P2 = reshape([PX(:,1) PY(:,1) PX(:,2) PY(:,2) PX(:,3) PY(:,3)].', [], 1);
out = [P1; P2];
end

%% ------------------------------------------------------------------
function [PX, PY] = cv_predict(cur, t)
% 匀速外推（含横向速度）：速度由最近 0.2 s 位置差分估计；历史不足时用 vx 与航向
global EXP EXP_RT
Np = EXP.pred.N; tau = EXP.pred.dt * (1:Np).';
H = EXP_RT.cv_hist; nv = size(cur,1);
PX = zeros(Np, nv); PY = zeros(Np, nv);
old = find(H(:,1) <= t - 0.2 + 1e-9, 1, 'last');
for i = 1:nv
    if ~any(cur(i,:) ~= 0), continue; end
    if ~isempty(old)
        dtt = t - H(old,1);
        vx = (cur(i,1) - H(old, 2*i))   / dtt;
        vy = (cur(i,2) - H(old, 2*i+1)) / dtt;
    else
        hd = deg2rad(cur(i,4));        % 与原 vehicletrajectorypredictor 运动学分支相同（输入航向已在 perception 块减 90°）
        vx = cur(i,3) * cos(hd); vy = 0;
    end
    PX(:,i) = cur(i,1) + vx * tau;
    PY(:,i) = cur(i,2) + vy * tau;
end
end

function [PX, PY] = apply_noise(PX, PY, cur, t)
global EXP EXP_RT
N = EXP.noise; rs = EXP_RT.noise_stream;
Np = size(PX,1); tau = EXP.pred.dt * (1:Np).';
switch lower(N.type)
    case 'none'
    case 'iid'
        PX = PX + N.pos_std * randn(rs, size(PX));
        PY = PY + N.pos_std * randn(rs, size(PY));
    case 'drift'
        ev = N.vel_std * randn(rs, 2, size(PX,2));
        PX = PX + tau * ev(1,:);
        PY = PY + tau * ev(2,:);
    case 'delay'
        % 预测基于 delay 秒之前的观测：取缓存中对应时刻的原始预测并重新对齐到当前时间
        EXP_RT.raw_hist(end+1) = struct('t', t, 'PX', PX, 'PY', PY, 'cur', cur(:,1:2));
        EXP_RT.raw_hist([EXP_RT.raw_hist.t] < t - N.delay - 0.2) = [];
        j = find([EXP_RT.raw_hist.t] <= t - N.delay + 1e-9, 1, 'last');
        if ~isempty(j)
            [PX, PY] = shift_prediction(EXP_RT.raw_hist(j), t, tau);
        end
    otherwise
        error('apply_noise:type', '未知噪声类型 %s', N.type);
end
end

function [PX, PY] = shift_prediction(raw, t, tau)
% 始终由原始采样点对齐，避免多次平移改变已缓存预测的形状。
tg = [0; tau];
tq = tau + t - raw.t;
PX = interp1(tg, [raw.cur(:,1).'; raw.PX], tq, 'linear', 'extrap');
PY = interp1(tg, [raw.cur(:,2).'; raw.PY], tq, 'linear', 'extrap');
end
