function result = evaluate_trajectory(x, cfg, keep_series)
% 根据一条染色体完成完整 XYZ 轨迹评价。

if nargin < 3
    keep_series = false;
end

raw_points = load_path_points(cfg.files.input_csv);
weights = x(1:cfg.nsga.num_weights);
time_scale = x(cfg.nsga.num_weights + 1:end);

[smooth_path, curve, u] = nurbs_global_smoothing(raw_points, weights, time_scale, cfg);
arc = arc_length_parameterization(curve, u, cfg.sampling.num_points);
geom = compute_curvature(arc.sample_points, arc.S);
constraints = generate_velocity_constraints(geom.kappa, geom.tangent, cfg);
profile = forward_backward_scan(arc.S, constraints.Vlimit, cfg);
motion = velocity_planning_7th(arc.S, profile, time_scale, cfg);
xyz = xyz_motion(arc.sample_points, arc.S, motion, geom.tangent);

err = contour_error(raw_points, smooth_path);
vibration = sqrt(mean(sum(xyz.jerk.^2, 2)));

raw_time = motion.time(end);
raw_vibration = vibration;
[time_obj, error_obj, vibration_obj, constraint] = apply_contour_error_constraint( ...
    raw_time, err, raw_vibration, cfg);

result.objectives.time = time_obj;
result.objectives.error = error_obj;
result.objectives.vibration = vibration_obj;
result.raw_objectives.time = raw_time;
result.raw_objectives.error = err;
result.raw_objectives.vibration = raw_vibration;
result.constraint = constraint;

if keep_series
    result.raw_points = raw_points;
    result.smooth_path = smooth_path;
    result.curve = curve;
    result.u = u;
    result.arc = arc;
    result.geom = geom;
    result.constraints = constraints;
    result.motion = motion;
    result.xyz = xyz;
end
end

function points = load_path_points(input_csv)
% 缓存 CSV 离散点，避免 NSGA-II 目标函数评估时反复读盘。
persistent cached_file cached_points cached_stamp
info = dir(input_csv);
if isempty(info)
    error('找不到输入 CSV 文件：%s', input_csv);
end

if isempty(cached_points) || ~strcmp(cached_file, input_csv) || cached_stamp ~= info.datenum
    cached_file = input_csv;
    cached_stamp = info.datenum;
    cached_points = preprocess_points(readmatrix(input_csv));
end
points = cached_points;
end

function points = preprocess_points(points)
% 清理 CSV 点数据，保证格式为 N x 3 且去除相邻重复点。
points = points(:, 1:3);
points = points(all(isfinite(points), 2), :);
if size(points, 1) < 2
    error('输入 CSV 至少需要包含两个三维路径点。');
end
d = [true; vecnorm(diff(points), 2, 2) > 1e-10];
points = points(d, :);
end

function err = contour_error(raw_points, smooth_path)
% 最大轮廓误差：每个原始离散点到 NURBS 光顺轨迹的最近距离最大值。
block_size = 1000;
dist_min = inf(size(raw_points, 1), 1);
for start_id = 1:block_size:size(smooth_path, 1)
    stop_id = min(start_id + block_size - 1, size(smooth_path, 1));
    block = smooth_path(start_id:stop_id, :);
    dx = raw_points(:, 1) - block(:, 1)';
    dy = raw_points(:, 2) - block(:, 2)';
    dz = raw_points(:, 3) - block(:, 3)';
    dist_min = min(dist_min, min(sqrt(dx.^2 + dy.^2 + dz.^2), [], 2));
end
err = max(dist_min);
end

function [time_obj, error_obj, vibration_obj, constraint] = apply_contour_error_constraint(time, err, vibration, cfg)
% 最大轮廓误差约束。
%
% NSGA-II 原框架没有显式约束接口，因此采用罚函数法：
% 当 err > max_contour_error 时，对三个目标同时增加罚值，使超限解
% 在非支配排序中处于明显劣势。
if ~isfield(cfg, 'constraints') || ~isfield(cfg.constraints, 'max_contour_error')
    max_error = Inf;
else
    max_error = cfg.constraints.max_contour_error;
end
if ~isfield(cfg, 'constraints') || ~isfield(cfg.constraints, 'contour_error_penalty')
    penalty_weight = 1e6;
else
    penalty_weight = cfg.constraints.contour_error_penalty;
end

violation = max(0, err - max_error);
if isinf(max_error)
    violation_ratio = 0;
else
    violation_ratio = violation / max(max_error, eps);
end
penalty = penalty_weight * violation_ratio;

time_obj = time + penalty;
error_obj = err + penalty;
vibration_obj = vibration + penalty;

constraint.max_contour_error = max_error;
constraint.contour_error = err;
constraint.violation = violation;
constraint.violation_ratio = violation_ratio;
constraint.penalty = penalty;
constraint.feasible = violation <= 0;
end
