function arc = arc_length_parameterization(curve, u, num_samples)
% 弧长重参数化：建立 u->S 和 S->u，并输出等弧长采样点。

points = evaluate_nurbs_curve(curve.control_points, curve.weights, curve.degree, curve.knots, u);
d = [0; vecnorm(diff(points), 2, 2)];
S_raw = cumsum(d);
[S_unique, ia] = unique(S_raw, 'stable');
u_unique = u(ia);
points_unique = points(ia, :);

S = linspace(0, S_unique(end), num_samples)';
u_sample = interp1(S_unique, u_unique, S, 'linear', 'extrap');
sample_points = interp1(S_unique, points_unique, S, 'pchip');

arc.S = S;
arc.ds = mean(diff(S));
arc.u = u_sample;
arc.sample_points = sample_points;
arc.total_length = S(end);
end
