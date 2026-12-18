function disable_prescan_viewer(project_folder)
%DISABLE_PRESCAN_VIEWER Run the driving simulation without the HumanView viewer.
% HumanView_1 has no camera-image output in this experiment. Its viewer can
% block the PreScan StartFcn before CarSim and the controller start running.

experiment_file = fullfile(project_folder, 'automatic_driving.pb');
experiment = prescan.api.experiment.loadExperimentFromFile(experiment_file);
viewers = prescan.api.viewer.getViewers(experiment);

if ~isempty(viewers)
    for viewer_index = 1:numel(viewers)
        viewers(viewer_index).remove();
    end
    experiment.saveToFile(experiment_file);
end

% PreScan 2206 also reads this generated protobuf assignment file. An empty
% file represents an empty viewer-assignment list.
assignment_file = fullfile(project_folder, 'viewer_assignment.bin');
assignment_handle = fopen(assignment_file, 'wb');
if assignment_handle < 0
    error('MCTS:ViewerAssignment', 'Cannot clear the viewer assignment at %s.', assignment_file);
end
fclose(assignment_handle);
end
