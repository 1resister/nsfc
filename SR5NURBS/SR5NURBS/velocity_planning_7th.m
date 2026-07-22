function motion = velocity_planning_7th(S, profile, time_scale, cfg)
% 七次多项式速度规划。
%
% 使用标准零速度、零加速度、零跃度端点边界的七次 S 曲线：
% q(t)=35r^4-84r^5+70r^6-20r^7, r=t/T。
% 该多项式满足 q(0)=0, q(1)=1，并使两端 v/a/j 全部为 0。

L = S(end);
scale = mean(max(time_scale, 1e-6));

% 按全局速度、加速度、跃度约束修正总时长。
% 注意：profile.V 中还包含曲率和 XYZ 单轴速度约束，后面会做逐点校核。
effective_vmax = max(min(cfg.limits.Vmax, max(profile.V)), 1e-6);
T_v = L * 2.1875 / effective_vmax;
T_a = sqrt(L * 7.5132 / cfg.limits.Amax);
T_j = nthroot(L * 52.5 / cfg.limits.Jmax, 3);
T_min = max([T_v, T_a, T_j, 1e-3]);

% time_scale 作为优化变量只允许在最短可行时间基础上放慢，不再用平均速度
% 直接估计总时间，避免速度远低于约束值。
nominal_scale = mean([cfg.bounds.time_lb(1), cfg.bounds.time_ub(1)]);
T = T_min * max(scale / nominal_scale, 1.0);

% 七次多项式是全局 S 曲线，必须额外检查每个弧长位置处的局部速度上限。
% 若超出 profile.V，则按最大超限比例拉长总时间，直到全部满足约束。
for iter = 1:20
    [t, q, dq, ddq, dddq] = seventh_profile(T, numel(S));
    S_poly = L * q;
    V_poly = L * dq;
    local_vmax = interp1(profile.S, profile.V, S_poly, 'linear', 'extrap');
    local_vmax = max(local_vmax, 1e-6);
    active = V_poly > 1e-4 * max(V_poly) & local_vmax > 1e-4 * effective_vmax;
    if any(active)
        ratio = max(V_poly(active) ./ local_vmax(active));
    else
        ratio = 1;
    end
    if ratio <= 1 + 1e-6
        break
    end
    T = T * ratio * 1.001;
end

motion.time = t;
motion.S = S_poly;
motion.path_velocity = V_poly;
motion.path_acceleration = L * ddq;
motion.path_jerk = L * dddq;
motion.coefficients = seventh_coefficients(0, L, T);
end

function [t, q, dq, ddq, dddq] = seventh_profile(T, n)
% 标准七次 S 曲线及其一、二、三阶导数。
t = linspace(0, T, n)';
r = t / T;
q = 35*r.^4 - 84*r.^5 + 70*r.^6 - 20*r.^7;
dq = (140*r.^3 - 420*r.^4 + 420*r.^5 - 140*r.^6) / T;
ddq = (420*r.^2 - 1680*r.^3 + 2100*r.^4 - 840*r.^5) / T^2;
dddq = (840*r - 5040*r.^2 + 8400*r.^3 - 4200*r.^4) / T^3;
end

function a = seventh_coefficients(s0, s1, T)
% 返回 s(t)=a0+a1*t+...+a7*t^7 的 8 个系数。
L = s1 - s0;
a = zeros(1, 8);
a(1) = s0;
a(5) = 35 * L / T^4;
a(6) = -84 * L / T^5;
a(7) = 70 * L / T^6;
a(8) = -20 * L / T^7;
end
