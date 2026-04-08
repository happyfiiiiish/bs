%% 初始化地图和障碍物（所有示例共享此配置）
clear; clc; close all;

% 定义地图范围和起止点
map_size = [100, 100];         
Start = [1, 1];                 
Goal = [100, 100];

% 障碍物参数（每个障碍物为中心坐标的2x2方块）
% Obs = [10,12;  95,95;  35,25;  50,45;  60,50;  
%       85,70;  60,60;  90,50;  65,60;  45,10];
Obs = generate_random_obstacles([100 100], 50, 8);

% 绘制基础地图
figure;
hold on;
axis equal;
axis([0 map_size(1) 0 map_size(2)]);
xlabel('X'); ylabel('Y');
title('Obstacle Avoidance Path Planning');

% 绘制起止点
scatter(Start(1), Start(2), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
text(Start(1), Start(2), 'Start', 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'right');
scatter(Goal(1), Goal(2), 100, 'r', 'filled', 'MarkerEdgeColor', 'k');
text(Goal(1), Goal(2), 'Goal', 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'right');

% 绘制障碍物（2x2方块）
for i = 1:size(Obs,1)
    rectangle('Position', [Obs(i,1)-1, Obs(i,2)-1, 2, 2], 'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'k');
end

% 调用A*并绘图
StartIndex = [Start(1), Start(2)];
GoalIndex = [Goal(1), Goal(2)];
path_AStar = AStar_Planner(StartIndex, GoalIndex, Obs, map_size);
plot(path_AStar(:,1)-1, path_AStar(:,2)-1, 'b-', 'LineWidth', 1.5);
hold on;


function path = AStar_Planner(Start, Goal, Obs, map_size)
    % ------输入规范化------
    Start = reshape(Start, 1, 2);
    Goal = reshape(Goal, 1, 2);
    
    % ------栅格地图初始化------
    gridMap = false(map_size(1), map_size(2));
    for i = 1:size(Obs,1)
        x_min = max(1, Obs(i,1)-1);
        x_max = min(map_size(1), Obs(i,1)+1);
        y_min = max(1, Obs(i,2)-1);
        y_max = min(map_size(2), Obs(i,2)+1);
        gridMap(x_min:x_max, y_min:y_max) = true;
    end
    
    % ------使用优先队列管理 OpenList------
    openList = PriorityQueue();
    closedList = containers.Map();
    cameFrom = containers.Map();
    gScore = containers.Map();
    
    % ------起点初始化------
    gScore(mat2str(Start)) = 0;
    hScore = abs(Start(1)-Goal(1)) + abs(Start(2)-Goal(2));
    openList.enqueue(Start, hScore);
    
    % ------主循环------
    while ~openList.isEmpty()
        [currentPos, ~] = openList.dequeue();
        closedList(mat2str(currentPos)) = true;
        
        % 终止条件判断
        if isequal(currentPos, Goal)
            path = reconstructPath(cameFrom, currentPos, Start);
            return;
        end
        
        % 邻居处理
        neighbors = getNeighbors(currentPos, map_size, gridMap);
        for k = 1:size(neighbors,1)
            neighbor = neighbors(k,:);
            if isKey(closedList, mat2str(neighbor))
                continue;
            end
            
            tentative_gScore = gScore(mat2str(currentPos)) + 1;
            if ~isKey(gScore, mat2str(neighbor)) || tentative_gScore < gScore(mat2str(neighbor))
                cameFrom(mat2str(neighbor)) = currentPos;
                gScore(mat2str(neighbor)) = tentative_gScore;
                fScore = tentative_gScore + abs(neighbor(1)-Goal(1)) + abs(neighbor(2)-Goal(2));
                if ~openList.containsPos(neighbor)
                    openList.enqueue(neighbor, fScore);
                end
            end
        end
    end
    error('No path found');
end


function neighbors = getNeighbors(pos, map_size, gridMap)
    neighbors = [];
    pos = reshape(pos, 1, 2);
    deltas = [-1, 0, 1];
    for dx = deltas
        for dy = deltas
            next = pos + [dx, dy];
            % 严格判断是否在 [1 ~ map_size(1), 1 ~ map_size(2)] 范围内
            if next(1) >= 1 && next(1) <= map_size(1) && ...
               next(2) >= 1 && next(2) <= map_size(2)
                if ~gridMap(next(1), next(2))
                    neighbors = [neighbors; next];
                end
            end
        end
    end
end

function path = reconstructPath(cameFrom, currentPos, startKey)
    path = [];
    while true
        path = [currentPos; path];  % 从终点回溯到起点
        if isequal(currentPos, startKey)
            break;
        end
        currentPos = cameFrom(mat2str(currentPos));
    end
end

% function h = getHeuristic(pos, goal)
%     % 曼哈顿距离
%     h = abs(pos(1) - goal(1)) + abs(pos(2) - goal(2));
% end

%% 生成随机障碍物
function Obs = generate_random_obstacles(map_size, num_obs, min_spacing)
% 输入参数:
%   map_size     - 地图尺寸 [x_max, y_max] (默认示例 [100 100])
%   num_obs      - 障碍物数量 (默认 50)
%   min_spacing  - 障碍物间最小间距 (默认 5)
% 输出:
%   Obs          - 障碍物坐标矩阵 (num_obs x 2)

    % 参数默认值
    if nargin < 1
        map_size = [100 100];  % 默认地图尺寸
    end
    if nargin < 2
        num_obs = 50;          % 默认障碍物数量
    end
    if nargin < 3
        min_spacing = 5;       % 默认最小间距
    end

    Obs = zeros(num_obs, 2);   % 初始化存储矩阵
    count = 1;
    
    while count <= num_obs
        % 生成候选障碍物坐标
        candidate = round(rand(1,2) .* map_size);
        
        % 检查新障碍物是否与已有障碍物过于靠近
        if count == 1
            valid = true;  % 第一个障碍物无需检查
        else
            distances = vecnorm(Obs(1:count-1,:) - candidate, 2, 2);
            valid = all(distances > min_spacing);
        end
        
        % 如果满足条件则保存
        if valid
            Obs(count,:) = candidate;
            count = count + 1;
        end
    end
end