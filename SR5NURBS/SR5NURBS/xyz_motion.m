function xyz = xyz_motion(sample_points, S, motion, tangent)
% 将路径速度分解为 XYZ 三轴速度，并计算加速度、跃度。

cfg = trajectory_config(fileparts(mfilename('fullpath')));
points_t = interp1(S, sample_points, motion.S, 'pchip');
tangent_t = interp1(S, tangent, motion.S, 'pchip', 'extrap');
tangent_t = smooth_columns(tangent_t, cfg);
tangent_t = tangent_t ./ max(vecnorm(tangent_t, 2, 2), 1e-9);

velocity = tangent_t .* motion.path_velocity;
velocity = smooth_columns(velocity, cfg);
velocity = enforce_axis_velocity(velocity, cfg.limits.xyz_vmax);
acceleration = zeros(size(velocity));
jerk = zeros(size(velocity));
for j = 1:3
    acceleration(:, j) = gradient(velocity(:, j), motion.time);
end
acceleration = smooth_columns(acceleration, cfg);
for j = 1:3
    jerk(:, j) = gradient(acceleration(:, j), motion.time);
end
jerk = smooth_columns(jerk, cfg);

xyz.points = points_t;
xyz.velocity = velocity;
xyz.acceleration = acceleration;
xyz.jerk = jerk;
end

function y = smooth_columns(x, cfg)
% 对列数据做轻微平滑，降低离散微分带来的尖峰。
if ~isfield(cfg, 'smoothing') || ~cfg.smoothing.enable_xyz
    y = x;
    return
end

win = min(cfg.smoothing.window, size(x, 1));
if mod(win, 2) == 0
    win = win - 1;
end
if win < 5
    y = x;
    return
end
y = smoothdata(x, 1, 'sgolay', win);
end

function velocity = enforce_axis_velocity(velocity, xyz_vmax)
% 平滑后再次按三轴速度上限做比例校核。
scale = max(abs(velocity) ./ xyz_vmax, [], 2);
idx = scale > 1;
velocity(idx, :) = velocity(idx, :) ./ scale(idx);
end
