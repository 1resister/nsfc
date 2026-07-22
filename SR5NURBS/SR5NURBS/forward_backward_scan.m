function profile = forward_backward_scan(S, Vlimit, cfg)
% 速度前瞻：前向和后向扫描，保证相邻点满足加速度约束。
% 跃度最终由七次多项式规划平滑化，避免速度跳变。

V = min(Vlimit(:), cfg.limits.Vmax);
V(1) = 0;
V(end) = 0;

for i = 2:numel(S)
    ds = max(S(i) - S(i - 1), eps);
    V(i) = min(V(i), sqrt(V(i - 1)^2 + 2 * cfg.limits.Amax * ds));
end

for i = numel(S)-1:-1:1
    ds = max(S(i + 1) - S(i), eps);
    V(i) = min(V(i), sqrt(V(i + 1)^2 + 2 * cfg.limits.Amax * ds));
end

profile.S = S;
profile.V = smoothdata(V, 'movmean', max(5, round(numel(V) * 0.01)));
profile.V = min(profile.V, min(Vlimit(:), cfg.limits.Vmax));
profile.V(1) = 0;
profile.V(end) = 0;
end
