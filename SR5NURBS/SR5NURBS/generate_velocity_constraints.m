function constraints = generate_velocity_constraints(kappa, tangent, cfg)
% 根据路径速度、三轴速度和曲率法向加速度限制生成速度上限。

vc = sqrt(cfg.limits.Acmax ./ max(kappa, 1e-9));
v_axis = inf(size(kappa));
for i = 1:3
    axis_limit = cfg.limits.xyz_vmax(i) ./ max(abs(tangent(:, i)), 1e-6);
    v_axis = min(v_axis, axis_limit);
end

constraints.Vlimit = min([cfg.limits.Vmax * ones(size(kappa)), vc, v_axis], [], 2);
constraints.Vlimit(~isfinite(constraints.Vlimit)) = cfg.limits.Vmax;
constraints.Vlimit = max(constraints.Vlimit, 1e-4);
constraints.Vc = vc;
end
