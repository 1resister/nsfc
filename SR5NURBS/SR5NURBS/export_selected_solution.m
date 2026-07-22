function export_selected_solution(selected_solution_id)
% 根据已有 chromosome_final.txt 导出指定 Pareto 前沿解。
%
% 用法：
%   export_selected_solution(3)
%
% 如果不传入编号，则读取 trajectory_config.m 中的
% cfg.selection.selected_solution_id。

project_root = fileparts(mfilename('fullpath'));
addpath(genpath(project_root));
cfg = trajectory_config(project_root);

if nargin >= 1
    cfg.selection.selected_solution_id = selected_solution_id;
end

if ~isfile(cfg.files.chromosome_final)
    error('未找到 chromosome_final.txt，请先运行 main_function 完成 NSGA-II 优化。');
end
if isnan(cfg.selection.selected_solution_id)
    error('请提供 selected_solution_id，例如 export_selected_solution(3)。');
end

chromosome = load(cfg.files.chromosome_final);
candidates = list_pareto_candidates(chromosome, cfg);
selected_id = cfg.selection.selected_solution_id;
row = find(candidates(:, 1) == selected_id, 1);
if isempty(row)
    error('selected_solution_id=%d 不在 Pareto 前沿候选解中。', selected_id);
end

V = cfg.nsga.num_variables;
chromosome_row = candidates(row, 5);
x = chromosome(chromosome_row, 1:V);
result = evaluate_trajectory(x, cfg, true);
export_results(result, chromosome, candidates, selected_id, cfg);
visualization(result, chromosome, candidates, selected_id, cfg);

fprintf('已导出 Pareto 前沿解 %d 到 %s\\n', selected_id, ...
    fullfile(cfg.output_dir, sprintf('solution_%03d', selected_id)));
end
