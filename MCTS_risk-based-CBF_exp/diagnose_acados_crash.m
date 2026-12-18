%% diagnose_acados_crash.m — 诊断 acados 第二次仿真卡死的具体原因
%
%  在第一次仿真成功后、第二次仿真前运行此脚本

disp('========================================');
disp('  acados 第二次仿真卡死诊断工具');
disp('========================================');

fprintf('\n【检查 1】MEX 文件锁定状态\n');
mex_list = inmem;
acados_mex = mex_list(contains(mex_list, 'acados'));
if ~isempty(acados_mex)
    fprintf('  [WARN] 仍有 %d 个 acados MEX 文件驻留在内存中:\n', length(acados_mex));
    for i = 1:length(acados_mex)
        fprintf('    - %s\n', acados_mex{i});
    end
    fprintf('  >> 执行: clear mex\n');
else
    fprintf('  [OK] 无 acados MEX 残留\n');
end

fprintf('\n【检查 2】slprj 加速缓存\n');
if exist('slprj', 'dir')
    fprintf('  [WARN] slprj 缓存目录存在，可能锁定了旧版本 DLL\n');
    fprintf('  >> 执行: rmdir slprj /s\n');
else
    fprintf('  [OK] 无加速缓存\n');
end

fprintf('\n【检查 3】仿真模式\n');
try
    mode = get_param('automatic_driving_cs', 'SimulationMode');
    fprintf('  当前模式: %s\n', mode);
    if contains(mode, 'accelerator') || contains(mode, 'rapid')
        fprintf('  [WARN] Accelerator 模式会缓存 S-Function 状态\n');
        fprintf('  >> 执行: set_param(''automatic_driving_cs'', ''SimulationMode'', ''normal'')\n');
    else
        fprintf('  [OK] 使用 Normal 模式\n');
    end
catch
    fprintf('  模型未打开，跳过\n');
end

fprintf('\n【检查 4】Fast Restart 状态\n');
try
    fr = get_param('automatic_driving_cs', 'FastRestart');
    fprintf('  Fast Restart: %s\n', fr);
    if strcmp(fr, 'on')
        fprintf('  [WARN] Fast Restart 会阻止 S-Function 重新初始化\n');
    end
catch
end

fprintf('\n【检查 5】残留的图形句柄\n');
figs = findall(0, 'Type', 'figure');
if length(figs) > 0
    fprintf('  [INFO] 有 %d 个 figure 窗口打开\n', length(figs));
    fprintf('  >> 执行: close all\n');
end

fprintf('\n【检查 6】全局变量残留\n');
global_vars = who('global');
fprintf('  当前全局变量: %s\n', strjoin(global_vars, ', '));

fprintf('\n========================================\n');
fprintf('【推荐的清理步骤】\n');
fprintf('  bdclose all\n');
fprintf('  clear mex\n');
fprintf('  clear global\n');
fprintf('  close all\n');
fprintf('  rmdir slprj /s\n');
fprintf('  然后重新运行: run_simulation\n');
fprintf('========================================\n');
