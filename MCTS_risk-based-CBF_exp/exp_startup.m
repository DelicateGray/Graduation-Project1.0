function exp_startup()
%EXP_STARTUP 加载实验副本及本机 PreScan、CarSim 依赖。
proj = fileparts(mfilename('fullpath'));
cd(proj);

if isempty(which('mbxruntime.callbacks.PreLoadFcn')) || ~libisloaded('prescan_api_experiment')
    prescan_root = 'C:\Program Files\Simcenter Prescan\Prescan_2206';
    init = fullfile(prescan_root, 'matlab', 'MatlabInitialisation');
    assert(isfolder(init), 'exp_startup:prescan', '请从 PreScan 2206 启动 MATLAB，或核对 PreScan 安装路径。');
    setenv('PRESCAN', prescan_root);
    setenv('PRESCAN_BUILD', prescan_root);
    setenv('PRESCAN_DATA', prescan_root);
    bin = fullfile(prescan_root, 'bin');
    setenv('PATH', [bin pathsep getenv('PATH')]);
    addpath(genpath(fullfile(prescan_root, 'matlab')), bin);
    prescan_startup(prescan_root);
    libraries = dir(fullfile(prescan_root, 'Plugins', '**', '*.mdl'));
    plugin_folders = unique({libraries.folder});
    if ~isempty(plugin_folders), addpath(plugin_folders{:}); end
end

if isempty(which('Solver_SF'))
    carsim_solver = 'G:\Carsim2020\Programs\solvers\Matlab84+';
    assert(isfolder(carsim_solver), 'exp_startup:carsim', '未找到 CarSim 2020 Simulink 求解器目录。');
    addpath(carsim_solver);
    setenv('PATH', [carsim_solver pathsep getenv('PATH')]);
end

acados_env_variables_windows;
fprintf('实验工程：%s\n', proj);
end
