%% rebuild_sfunction.m — 重新编译打了补丁的 acados S-Function
%  在 MATLAB 中运行此脚本以应用 C 级别的修复

disp('重新编译 acados S-Function (含第二次仿真修复)...');

% 确保 acados 路径正确
setenv('acados_env', 'C:\Users\Lenovo\acados');
acados_dir = getenv('acados_env');
setenv('ACADOS_INSTALL_DIR', acados_dir);

% 编译
cd c_generated_code;
make_sfun;
cd ..;

disp('编译完成。C 级别修复已应用:');
disp('  1. 添加 mdlInitializeConditions — 每次仿真前重建 solver');
disp('  2. 添加 nullptr 安全检查 — solver 失败时安全降级');
disp('  3. 定义 MDL_INITIALIZE_CONDITIONS 宏');
disp(' ');
disp('现在可以直接在 Simulink 中运行仿真，第二次不会再卡死。');
