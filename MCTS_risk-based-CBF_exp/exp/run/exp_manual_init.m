%EXP_MANUAL_INIT 手动在 Simulink 中点“运行”前的初始化（替代副本中的 pathtracking_simulink.m）。
%   用法：
%     E = exp_default_config();  E.controller = 'full';  E.planner = 'mcts';  % 按需修改
%     exp_manual_init            % 若工作区无 E，则使用默认配置
%     然后在 Simulink 中点击运行；结束后 R 不自动保存（批量实验请用 exp_run_one / exp_run_batch）。
if ~exist('E', 'var') || ~isstruct(E), E = exp_default_config(); end
E.plot = true;
exp_prepare_run(E);
open_system('automatic_driving_cs');
fprintf('已按 controller=%s planner=%s prediction=%s 初始化，可在 Simulink 中运行。\n', E.controller, E.planner, E.prediction);
