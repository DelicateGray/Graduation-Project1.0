%
% Copyright (c) The acados authors.
%
% This file is part of acados.
%
% The 2-Clause BSD License
%
% Redistribution and use in source and binary forms, with or without
% modification, are permitted provided that the following conditions are met:
%
% 1. Redistributions of source code must retain the above copyright notice,
% this list of conditions and the following disclaimer.
%
% 2. Redistributions in binary form must reproduce the above copyright notice,
% this list of conditions and the following disclaimer in the documentation
% and/or other materials provided with the distribution.
%
% THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
% AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
% IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
% ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
% LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
% CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
% SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
% INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
% CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
% ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
% POSSIBILITY OF SUCH DAMAGE.;

%% Configure acados, CasADi, and this project's MATLAB paths.
acados_dir = getenv('acados_env');
if isempty(acados_dir)
    acados_dir = fullfile(getenv('USERPROFILE'), 'acados');
end
casadi_dir = fullfile(acados_dir, 'external', 'casadi-matlab', 'casadi-3.5.5');
matlab_interface_dir = fullfile(acados_dir, 'interfaces', 'acados_matlab_octave');
mex_template_dir = fullfile(matlab_interface_dir, 'acados_template_mex');

if ~isfolder(matlab_interface_dir) || ~isfolder(casadi_dir)
    error('Set acados_env to the acados installation containing the MATLAB interface and CasADi 3.5.5. Current path: %s', acados_dir);
end
addpath(matlab_interface_dir);
if isfolder(mex_template_dir)
    addpath(mex_template_dir);
end
addpath(casadi_dir);

project_folder = fileparts(mfilename('fullpath'));
project_paths = split(genpath(project_folder), pathsep);
keep = ~cellfun(@isempty, project_paths) & ...
    ~contains(project_paths, {'slprj', '.tmp_slx', '.git', 'c_generated_code_bak_', ...
    'carsim_input', 'carsim_output'}) & ...
    cellfun(@isempty, regexp(project_paths, '[\\/]tp[0-9a-f]+_', 'once'));
addpath(project_paths{keep});

setenv('acados_env', acados_dir);
setenv('ACADOS_INSTALL_DIR', acados_dir);
setenv('ENV_RUN', 'true');
