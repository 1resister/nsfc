%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 三轴机床 NURBS 轨迹规划与 NSGA-II 多目标优化主入口
%
% 流程：
% CSV 离散点 -> NURBS 全局光顺 -> 弧长重参数化 -> 曲率/约束 ->
% 七次多项式速度规划 -> XYZ 速度/加速度/跃度 -> NSGA-II Pareto 优化
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

close all; clear; clc

project_root = fileparts(mfilename('fullpath'));
addpath(genpath(project_root));

cfg = trajectory_config(project_root);

%% NSGA-II 参数。算法框架保持原项目接口，仅替换变量含义和目标函数。
pop = cfg.nsga.pop;
gen = cfg.nsga.gen;
M = 3;
V = cfg.nsga.num_variables;

min_range = [cfg.bounds.weights_lb cfg.bounds.time_lb];
max_range = [cfg.bounds.weights_ub cfg.bounds.time_ub];

NSGA2(pop, gen, M, V, min_range, max_range);

%% 输出最终种群 Pareto 前沿解，按配置选择解后导出轨迹、CSV 和图形。
if isfile(cfg.files.chromosome_final)
    chromosome = load(cfg.files.chromosome_final);
    candidates = list_pareto_candidates(chromosome, cfg);
    disp('Pareto 前沿候选解已写入 output/pareto_candidates.csv。');
    disp(candidates(:, 1:4));

    if ~isnan(cfg.selection.selected_solution_id)
        selected_id = cfg.selection.selected_solution_id;
        row = find(candidates(:, 1) == selected_id, 1);
        if isempty(row)
            error('selected_solution_id=%d 不在 Pareto 前沿候选解中。', selected_id);
        end
        chromosome_row = candidates(row, 5);
        best_x = chromosome(chromosome_row, 1 : V);
        result = evaluate_trajectory(best_x, cfg, true);
        export_results(result, chromosome, candidates, selected_id, cfg);
        visualization(result, chromosome, candidates, selected_id, cfg);
    else
        disp('请在 trajectory_config.m 中设置 cfg.selection.selected_solution_id 后重新运行，以导出指定解。');
    end
end
