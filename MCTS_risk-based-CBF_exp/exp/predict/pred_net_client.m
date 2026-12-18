function [PX, PY] = pred_net_client(vin, t) %#ok<INUSD>
%PRED_NET_CLIENT 第五章接口占位：第二章自监督预测网络（UDP-HIL 至 Jetson 或本机 ORT）。
%   约定：输入当前周车状态（历史由本函数自行缓存，3 s@5 Hz → 15 点，6 维特征），
%   输出 PX, PY 为 61×3，节点 j 对应 t + 0.05 j（5 Hz 输出需线性插值到 50 ms）。
%   第三、四章实验不使用本接口。
error('pred_net_client:notImplemented', ...
    '第二章网络接入在第五章实施，第三/四章请使用 EXP.prediction = ''oracle'' / ''cv'' / ''lstm''。');
end
