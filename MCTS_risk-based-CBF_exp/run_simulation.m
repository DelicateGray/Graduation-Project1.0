%% Compatibility entry point for the two-step MATLAB setup.
cd(fileparts(mfilename('fullpath')));
acados_env_variables_windows;
pathtracking_simulink;
