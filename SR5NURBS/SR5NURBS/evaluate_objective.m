function obj = evaluate_objective(x, M, V)
% 评价 NSGA-II 染色体的三目标函数。
%
% 输入：
%   x(1:20)  NURBS 权重变量，用于改变光顺轨迹的形状。
%   x(21:35) 时间/速度节点倍率，用于影响七次速度规划总时长。
%
% 输出：
%   obj = [总加工时间, 最大轮廓误差, 振动指标]
%
% 本函数不再调用 SR5、DH 或逆运动学，所有目标均直接基于 XYZ 轨迹计算。

if V ~= numel(x)
    x = x(1:V);
end

cfg = trajectory_config(fileparts(mfilename('fullpath')));
result = evaluate_trajectory(x, cfg, false);

obj(1) = result.objectives.time;
obj(2) = result.objectives.error;
obj(3) = result.objectives.vibration;

if length(obj) ~= M
    error('目标函数数量与 NSGA-II 配置不一致。');
end
end
