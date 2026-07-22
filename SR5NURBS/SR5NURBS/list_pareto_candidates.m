function candidates = list_pareto_candidates(chromosome, cfg)
% 从最终种群提取 rank=1 的 Pareto 前沿候选解，并写出候选表。
%
% candidates 列含义：
% solution_id, Time, Error, Vibration, chromosome_row, weights..., time_nodes...

if ~exist(cfg.output_dir, 'dir')
    mkdir(cfg.output_dir);
end

V = cfg.nsga.num_variables;
M = 3;
rank_col = V + M + 1;

if size(chromosome, 2) >= rank_col
    front_rows = find(chromosome(:, rank_col) == 1);
else
    front_rows = (1:size(chromosome, 1))';
end

front = chromosome(front_rows, :);
[~, order] = sortrows(front(:, V + 1 : V + M), [1 2 3]);
front = front(order, :);
front_rows = front_rows(order);

solution_id = (1:size(front, 1))';
candidates = [solution_id front(:, V + 1 : V + M) front_rows front(:, 1:V)];

var_names = ["solution_id","Time","Error","Vibration","chromosome_row"];
for i = 1:cfg.nsga.num_weights
    var_names(end + 1) = "weight_" + string(i);
end
for i = 1:cfg.nsga.num_time_nodes
    var_names(end + 1) = "time_node_" + string(i);
end

T = array2table(candidates, 'VariableNames', cellstr(var_names));
writetable(T, fullfile(cfg.output_dir, 'pareto_candidates.csv'));
end
