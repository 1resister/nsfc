function visualization(result, chromosome, candidates, selected_id, cfg)
% 自动生成所选解图形：轨迹、曲率-弧长、路径运动量-时间、XYZ三方向运动量-时间。

if ~exist(cfg.output_dir, 'dir')
    mkdir(cfg.output_dir);
end
solution_dir = fullfile(cfg.output_dir, sprintf('solution_%03d', selected_id));
if ~exist(solution_dir, 'dir')
    mkdir(solution_dir);
end

fig = figure('Name', 'XYZ Trajectory');
plot3(result.raw_points(:,1), result.raw_points(:,2), result.raw_points(:,3), 'ro--'); hold on
plot3(result.smooth_path(:,1), result.smooth_path(:,2), result.smooth_path(:,3), 'b-', 'LineWidth', 1.5);
grid on; axis equal; xlabel('X'); ylabel('Y'); zlabel('Z');
legend('原始离散点', 'NURBS光顺轨迹');
saveas(fig, fullfile(solution_dir, 'trajectory.png'));

plot_series(result.arc.S, result.geom.kappa, 'S', 'kappa', fullfile(solution_dir, 'curvature_vs_arc_length.png'));
plot_series(result.motion.time, result.motion.path_velocity, 'time', 'V', fullfile(solution_dir, 'velocity_vs_time.png'));
plot_series(result.motion.time, result.motion.path_acceleration, 'time', 'A', fullfile(solution_dir, 'acceleration_vs_time.png'));
plot_series(result.motion.time, result.motion.path_jerk, 'time', 'J', fullfile(solution_dir, 'jerk_vs_time.png'));
plot_xyz_series(result.motion.time, result.xyz.velocity, 'time', 'velocity', ...
    {'Vx','Vy','Vz'}, fullfile(solution_dir, 'xyz_velocity_vs_time.png'));
plot_xyz_series(result.motion.time, result.xyz.acceleration, 'time', 'acceleration', ...
    {'Ax','Ay','Az'}, fullfile(solution_dir, 'xyz_acceleration_vs_time.png'));
plot_xyz_series(result.motion.time, result.xyz.jerk, 'time', 'jerk', ...
    {'Jx','Jy','Jz'}, fullfile(solution_dir, 'xyz_jerk_vs_time.png'));

V = cfg.nsga.num_variables;
fig = figure('Name', 'Pareto Front');
plot3(chromosome(:,V+1), chromosome(:,V+2), chromosome(:,V+3), 'o'); hold on
selected = candidates(candidates(:, 1) == selected_id, :);
plot3(selected(2), selected(3), selected(4), 'rp', 'MarkerSize', 14, 'MarkerFaceColor', 'r');
grid on; xlabel('Time'); ylabel('Error'); zlabel('Vibration');
legend('最终种群', '当前选择');
saveas(fig, fullfile(solution_dir, 'pareto_front_selected.png'));
end

function plot_series(x, y, xl, yl, filename)
fig = figure('Name', yl);
plot(x, y, 'LineWidth', 1.2);
grid on; xlabel(xl); ylabel(yl);
saveas(fig, filename);
end

function plot_xyz_series(x, y, xl, yl, names, filename)
fig = figure('Name', yl);
plot(x, y(:, 1), 'LineWidth', 1.2); hold on
plot(x, y(:, 2), 'LineWidth', 1.2);
plot(x, y(:, 3), 'LineWidth', 1.2);
grid on; xlabel(xl); ylabel(yl);
legend(names{:});
saveas(fig, filename);
end
