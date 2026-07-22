function cfg = trajectory_config(project_root)
% 集中管理三轴机床轨迹规划、NURBS 和 NSGA-II 参数。

if nargin < 1 || isempty(project_root)
    project_root = fileparts(mfilename('fullpath'));
end

cfg.project_root = project_root;
cfg.output_dir = fullfile(project_root, 'output');

cfg.files.input_csv = fullfile(project_root, '5stars.csv');
cfg.files.chromosome_final = fullfile(project_root, 'chromosome_final.txt');

cfg.nurbs.degree = 5;
cfg.nurbs.num_control_points = 20;
cfg.nurbs.eval_points = 500;

cfg.sampling.num_points = 600;

% XYZ 速度/加速度/跃度由离散轨迹数值微分得到。适当平滑切向和中间导数，
% 可避免局部曲率变化在二次微分后被放大成不真实的跃度尖峰。
cfg.smoothing.enable_xyz = true;
cfg.smoothing.window = 21;

cfg.limits.Vmax = 1000;       % 路径最大速度
cfg.limits.Amax = 1000;       % 路径最大加速度
cfg.limits.Jmax = 10000;       % 路径最大跃度
cfg.limits.Acmax = 1000;      % 曲率法向加速度上限
cfg.limits.xyz_vmax = [500 500 500];

% 最大轮廓误差约束。单位与 CSV 坐标一致；设为 Inf 可关闭约束。
% 当最大轮廓误差超过该阈值时，目标函数会增加罚值，避免超限解进入前沿。
cfg.constraints.max_contour_error = 15.0;
cfg.constraints.contour_error_penalty = 1e6;

cfg.nsga.pop = 20;
cfg.nsga.gen = 100;
cfg.nsga.num_weights = cfg.nurbs.num_control_points;
cfg.nsga.num_time_nodes = 15;
cfg.nsga.num_variables = cfg.nsga.num_weights + cfg.nsga.num_time_nodes;
cfg.nsga.save_interval = 10;
cfg.nsga.plot_interval = 20;

% 前沿解选择。先运行一次生成 output/pareto_candidates.csv，再把需要导出的
% solution_id 填到这里；保持 NaN 时只列出候选解，不导出单个解。
cfg.selection.selected_solution_id = NaN;

cfg.bounds.weights_lb = 0.2 * ones(1, cfg.nsga.num_weights);
cfg.bounds.weights_ub = 1.0 * ones(1, cfg.nsga.num_weights);
cfg.bounds.time_lb = 0.6 * ones(1, cfg.nsga.num_time_nodes);
cfg.bounds.time_ub = 1.8 * ones(1, cfg.nsga.num_time_nodes);
end
