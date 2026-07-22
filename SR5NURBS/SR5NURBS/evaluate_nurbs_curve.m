function points = evaluate_nurbs_curve(control_points, weights, degree, knots, u)
% 使用 Cox-de Boor 基函数计算 NURBS 曲线点。

nctrl = size(control_points, 1);
points = zeros(numel(u), 3);
for k = 1:numel(u)
    uu = min(max(u(k), knots(1)), knots(end));
    if abs(uu - knots(end)) < eps
        uu = knots(end) - eps;
    end
    basis = zeros(1, nctrl);
    for i = 1:nctrl
        basis(i) = bspline_basis(i, degree, uu, knots);
    end
    wb = basis .* weights;
    denom = sum(wb);
    if denom < eps
        points(k, :) = control_points(min(k, nctrl), :);
    else
        points(k, :) = (wb * control_points) / denom;
    end
end
points(1, :) = control_points(1, :);
points(end, :) = control_points(end, :);
end

function val = bspline_basis(i, p, u, knots)
if p == 0
    val = double(knots(i) <= u && u < knots(i + 1));
    return
end

left_den = knots(i + p) - knots(i);
right_den = knots(i + p + 1) - knots(i + 1);
left = 0;
right = 0;
if left_den > eps
    left = (u - knots(i)) / left_den * bspline_basis(i, p - 1, u, knots);
end
if right_den > eps
    right = (knots(i + p + 1) - u) / right_den * bspline_basis(i + 1, p - 1, u, knots);
end
val = left + right;
end
