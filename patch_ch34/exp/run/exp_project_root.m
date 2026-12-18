function proj = exp_project_root()
%EXP_PROJECT_ROOT 返回 MCTS_risk-based-CBF_exp 工程根目录（本文件位于 <proj>\exp\run\）。
proj = fileparts(fileparts(fileparts(mfilename('fullpath'))));
end
