function export_results(result, chromosome, candidates, selected_id, cfg)
% 导出所选 Pareto 解的轨迹、运动学数据和完整前沿候选表。

if ~exist(cfg.output_dir, 'dir')
    mkdir(cfg.output_dir);
end

solution_dir = fullfile(cfg.output_dir, sprintf('solution_%03d', selected_id));
if ~exist(solution_dir, 'dir')
    mkdir(solution_dir);
end

writetable(array2table(result.smooth_path, 'VariableNames', {'X','Y','Z'}), ...
    fullfile(solution_dir, 'smooth_path.csv'));
writetable(array2table([result.motion.time result.motion.S result.xyz.velocity], ...
    'VariableNames', {'time','S','Vx','Vy','Vz'}), fullfile(solution_dir, 'velocity.csv'));
writetable(array2table([result.motion.time result.motion.S result.xyz.acceleration], ...
    'VariableNames', {'time','S','Ax','Ay','Az'}), fullfile(solution_dir, 'acceleration.csv'));
writetable(array2table([result.motion.time result.motion.S result.xyz.jerk], ...
    'VariableNames', {'time','S','Jx','Jy','Jz'}), fullfile(solution_dir, 'jerk.csv'));
writetable(array2table([result.arc.S result.geom.kappa result.geom.radius], ...
    'VariableNames', {'S','kappa','radius'}), fullfile(solution_dir, 'curvature.csv'));
writetable(array2table([result.motion.time result.motion.S result.motion.path_velocity ...
    result.motion.path_acceleration result.motion.path_jerk], ...
    'VariableNames', {'time','S','path_velocity','path_acceleration','path_jerk'}), ...
    fullfile(solution_dir, 'path_motion.csv'));

constraint_table = table(result.raw_objectives.time, result.raw_objectives.error, ...
    result.raw_objectives.vibration, result.constraint.max_contour_error, ...
    result.constraint.violation, result.constraint.penalty, result.constraint.feasible, ...
    'VariableNames', {'raw_time','raw_error','raw_vibration','max_contour_error', ...
    'error_violation','penalty','feasible'});
writetable(constraint_table, fullfile(solution_dir, 'constraint_status.csv'));

V = cfg.nsga.num_variables;
pareto = chromosome(:, V + 1 : V + 3);
writetable(array2table(pareto, 'VariableNames', {'Time','Error','Vibration'}), ...
    fullfile(cfg.output_dir, 'pareto_front.csv'));

selected_row = candidates(candidates(:, 1) == selected_id, :);
selected_names = candidate_variable_names(cfg);
writetable(array2table(selected_row, 'VariableNames', selected_names), ...
    fullfile(solution_dir, 'selected_solution.csv'));
end

function names = candidate_variable_names(cfg)
names = {'solution_id','Time','Error','Vibration','chromosome_row'};
for i = 1:cfg.nsga.num_weights
    names{end + 1} = sprintf('weight_%d', i);
end
for i = 1:cfg.nsga.num_time_nodes
    names{end + 1} = sprintf('time_node_%d', i);
end
end
