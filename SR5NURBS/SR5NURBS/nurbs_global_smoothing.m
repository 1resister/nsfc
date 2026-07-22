function [smooth_path, curve, u] = nurbs_global_smoothing(raw_points, weights, time_scale, cfg)
% 五次 NURBS 全局光顺。
%
% 控制点由原始离散点按弦长参数自动重采样得到；权重来自 NSGA-II 染色体。
% 节点向量由时间节点倍率生成，使优化能够影响曲线参数分布。

p = cfg.nurbs.degree;
nctrl = cfg.nurbs.num_control_points;
raw_s = cumulative_distance(raw_points);
target_s = linspace(0, raw_s(end), nctrl);
control_points = interp1(raw_s, raw_points, target_s, 'pchip');

weights = max(weights(:)', 1e-6);
knotvec = optimized_open_knot_vector(nctrl, p, time_scale);

curve.control_points = control_points;
curve.weights = weights;
curve.degree = p;
curve.knots = knotvec;

u = linspace(0, 1, cfg.nurbs.eval_points);
smooth_path = evaluate_nurbs_curve(control_points, weights, p, knotvec, u);
end

function s = cumulative_distance(points)
d = [0; vecnorm(diff(points), 2, 2)];
s = cumsum(d);
if s(end) < eps
    s = (0:size(points, 1)-1)';
end
end

function knotvec = optimized_open_knot_vector(nctrl, p, time_scale)
% 构造开放节点向量，内部节点由时间倍率的累计比例确定。
n_internal = nctrl - p - 1;
if n_internal <= 0
    knotvec = [zeros(1, p + 1) ones(1, p + 1)];
    return
end
t = abs(time_scale(:)');
if isempty(t) || sum(t) < eps
    internal = linspace(0, 1, n_internal + 2);
    internal = internal(2:end-1);
else
    tq = interp1(linspace(0, 1, numel(t)), t, linspace(0, 1, n_internal), 'linear', 'extrap');
    internal = cumsum(max(tq, 1e-6));
    internal = internal / (internal(end) + max(tq(end), 1e-6));
end
knotvec = [zeros(1, p + 1) internal ones(1, p + 1)];
end
