%% Initialize path tracking and open the model for manual simulation.
project_folder = fileparts(mfilename('fullpath'));
model_name = 'automatic_driving_cs';
model_file = fullfile(project_folder, [model_name '.slx']);

if isempty(which('casadi.interpolant'))
    error('Run acados_env_variables_windows.m from this project before initializing path tracking.');
end
solver_file = fullfile(project_folder, 'c_generated_code', ...
    ['acados_solver_sfunction_cbf_mpc_model.' mexext]);
if ~isfile(solver_file)
    error('The bundled EDRF CBF-MPC S-function was not found at %s.', solver_file);
end

if bdIsLoaded(model_name)
    if ~strcmp(get_param(model_name, 'SimulationStatus'), 'stopped')
        error('Stop the current automatic_driving_cs simulation before initializing.');
    end
    if ~strcmpi(get_param(model_name, 'FileName'), model_file)
        if strcmp(get_param(model_name, 'Dirty'), 'on')
            error('Save changes to the open automatic_driving_cs model before switching projects.');
        end
        close_system(model_name, 0);
    end
end

% PreScan and CarSim use files relative to the project directory.
cd(project_folder);
clear acados_solver_sfunction_cbf_mpc_model
clear global vehicle_history_trajectory planning_road_init last_lane_id is_first_time

init_edrf_mpc;
TrajectoryGenerator;
disable_prescan_viewer(project_folder);
open_system(model_file);
if strcmp(get_param(model_name, 'FastRestart'), 'on')
    set_param(model_name, 'FastRestart', 'off');
end
if ~strcmp(get_param(model_name, 'SimulationMode'), 'normal')
    set_param(model_name, 'SimulationMode', 'normal');
end
