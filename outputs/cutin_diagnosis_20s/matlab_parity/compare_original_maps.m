function compare_original_maps(inputdir, outputdir)
% Compare original MATLAB exp functions against the production C++ first frame.
here = fileparts(mfilename('fullpath'));
experiments = fileparts(fileparts(fileparts(here)));
addpath(genpath(fullfile(experiments,'MCTS_risk-based-CBF_exp','exp')));
global EXP
EXP = exp_default_config();
paths = readmatrix(fullfile(inputdir,'predictions.csv'));
nodes = readmatrix(fullfile(inputdir,'nodes.csv'));
queries = readmatrix(fullfile(inputdir,'queries.csv'));
PX = paths(:,2:2:6); PY = paths(:,3:2:7);
early_file = fullfile(fileparts(experiments),'MCTS_risk-based-CBF','AD_system','Risk_assessment','build_edrf_risk_map.m');
addpath(fileparts(early_file));
[early_x,early_y,early_full] = build_edrf_risk_map(0,PX,PY);
writegrid(fullfile(outputdir,'early_mcts_grid.csv'),early_full);
% Take the original function before its single final normalization to distinguish
% per-vehicle numerators using the shared peak of the all-vehicle map.
src = fileread(early_file);
normalizer = 'risk_map = risk_map ./ peak_risk;';
assert(numel(strfind(src,normalizer))==1);
src = strrep(src,' = build_edrf_risk_map(', ' = parity_early_raw(');
src = strrep(src,normalizer,'% Shared normalization is applied by the caller.');
fid=fopen(fullfile(inputdir,'parity_early_raw.m'),'w'); fprintf(fid,'%s',src); fclose(fid);
addpath(inputdir);
[~,~,raw_full]=parity_early_raw(0,PX,PY);
common_peak=max(raw_full(:));
assert(max(abs(early_full(:)-raw_full(:)/common_peak)) < 1e-14);
sel = {1:3,1,2,3}; labels = ["all";"left_front";"far_lead";"right_rear"];
W = EXP.mcts.w_risk .* EXP.mcts.gamma .^ max(0,ceil((0:60)' ./ EXP.plan.substeps)-1);
node_diff = zeros(4,1); query_diff = zeros(4,1);
c_cost = zeros(4,1); m_cost = zeros(4,1); early_cost=zeros(4,1); early_grid_diff=zeros(4,1);
out = array2table(queries(:,1:3),'VariableNames',{'t_s','ego_x_m','ego_y_m'});
for k = 1:numel(sel)
    slots = sel{k};
    [x,y,M,F] = planning_risk_map_patent(0,PX(:,slots),PY(:,slots));
    if k==1
        writegrid(fullfile(outputdir,'experiment_matlab_grid.csv'),M);
        scaled = early_full;
    else
        [~,~,raw_actor]=parity_early_raw(0,PX(:,slots),PY(:,slots));
        scaled=raw_actor ./ common_peak;
    end
    early_f = griddedInterpolant({early_y(:,1),early_x(1,:)},scaled,'linear','none');
    early_q = early_f(queries(:,3),queries(:,2));
    assert(size(M,1)==60 && size(M,2)==150 && numel(M)==size(nodes,1))
    assert(isequal(x([1,end]),[-10,120]) && isequal(y([1,end]),[-10,10]));
    m = F(queries(:,3),queries(:,2)); c = queries(:,3+k);
    node_diff(k) = max(abs(nodes(:,2+k)-M(:)));
    query_diff(k) = max(abs(c-m));
    c_cost(k) = W' * c; m_cost(k) = W' * m;
    early_cost(k) = W' * early_q;
    early_grid_diff(k)=max(abs(scaled(:)-M(:)));
    out.("cpp_"+labels(k)) = c;
    out.("matlab_"+labels(k)) = m;
    out.("early_matlab_"+labels(k)) = early_q;
end
T = table(labels,node_diff,query_diff,c_cost,m_cost,abs(c_cost-m_cost),'VariableNames',...
    {'map','max_abs_grid_error','max_abs_query_error','cpp_discounted_risk','matlab_discounted_risk','abs_cost_error'});
T.original_mcts_same_weighted_risk=early_cost;
T.max_abs_early_vs_experiment_grid=early_grid_diff;
T.early_shared_raw_peak=common_peak*ones(4,1);
writetable(T,fullfile(outputdir,'matlab_cpp_parity.csv'));
writetable(out,fullfile(outputdir,'straight_path_samples.csv'));
settings = ["exp_zero_base";"exp_maxnorm"];
raw_peak = zeros(2,1); full_risk = zeros(2,1); rear_risk=zeros(2,1);
original = EXP.prisk;
for j=1:2
    EXP.prisk=original;
    if j==1, EXP.prisk.a_base=0; end
    [~,~,R] = planning_risk_map_patent(0,PX,PY);
    raw_peak(j)=max(R(:));
    if j==2, EXP.prisk.normalize='max'; end
    [x,y,R,F] = planning_risk_map_patent(0,PX,PY);
    writegrid(fullfile(outputdir,settings(j)+"_grid.csv"),R);
    full_risk(j)=W'*F(queries(:,3),queries(:,2));
    EXP.prisk.normalize='none';
    [~,~,S]=planning_risk_map_patent(0,PX(:,3),PY(:,3));
    if j==2, S=S./raw_peak(j); end
    Fr=griddedInterpolant({y,x},S,'linear','none');
    rear_risk(j)=W'*Fr(queries(:,3),queries(:,2));
end
EXP.prisk=original;
A=table(settings,raw_peak,full_risk,rear_risk);
writetable(A,fullfile(outputdir,'single_change.csv'));disp(A);
fprintf('MATLAB %s\n%s\n',version,which('planning_risk_map_patent')); disp(T);
assert(all(node_diff<1e-12) && all(query_diff<1e-12) && all(abs(c_cost-m_cost)<1e-8));
end

function writegrid(path,grid)
fid=fopen(path,'w');
closefile=onCleanup(@() fclose(fid));
fmt=[repmat('%.17g,',1,size(grid,2)-1),'%.17g\n'];
fprintf(fid,fmt,grid.');
end
