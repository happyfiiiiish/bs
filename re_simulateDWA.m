%% 初始化地图和障碍物（所有示例共享此配置）
clear; clc; close all;

% 定义地图范围和起止点
map_size = [100, 100];         
Start = [0, 0];                 
Goal = [100, 100];

% 障碍物参数（每个障碍物为中心坐标的2x2方块）
% Obs = [10,12;  95,95;  35,25;  50,45;  60,50;  
%        85,70;  56,60;  90,50;  65,60;  45,10];
% Obs = generate_random_obstacles([100 100], 50, 8);

% 绘制基础地图
figure;
hold on;
grid on;
axis equal;
axis([0 map_size(1) 0 map_size(2)]);
xlabel('X'); ylabel('Y');
title('Obstacle Avoidance Path Planning');

% 绘制起止点
scatter(Start(1), Start(2), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
text(Start(1), Start(2), 'Start', 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'right');
scatter(Goal(1), Goal(2), 100, 'r', 'filled', 'MarkerEdgeColor', 'k');
text(Goal(1), Goal(2), 'Goal', 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'right');

% 调用DWA并绘图
[trajectory, Obs] = simulateDWA();

% 绘制障碍物（2x2方块）
for i = 1:size(Obs,1)
    rectangle('Position', [Obs(i,1)-1, Obs(i,2)-1, 2, 2], 'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'k');
end

% 绘制轨迹（只画位置）
plot(trajectory(:,1), trajectory(:,2), 'm-', 'LineWidth', 1.5);
hold on;

%% DWA 实现与轨迹仿真（修正索引错误）
function [trajectory, Obs] = simulateDWA()
    % 机器人参数
    robot.Radius = 1.5;          % 机器人半径（碰撞检测膨胀）
    robot.MaxSpeed = 2.0;        % 最大线速度
    robot.MaxOmega = 30*pi/180;  % 最大角速度
    robot.MinSpeed = 0.02;        % 最小线速度 可以强制行走
    robot.MinOmega = -30*pi/180; % 最小角速度
    robot.MaxAccel = 0.5;        % 最大线加速度
    robot.MaxDomega = 10*pi/180; % 最大角加速度

%     Obs = [10,12;  95,95;  35,25;  50,45;  60,50;  
%            85,70;  60,60;  90,50;  65,60;  45,10];
    Obs = generate_random_obstacles([100 100], 50, 8);
    
    % 初始状态 [x, y, theta, v, omega]
    Start = [0, 0]; 
    Goal = [100, 100];
    q = [Start(1), Start(2), pi/4, 2, 0];  % 初始速度为2
    
    % 轨迹记录（仅位置）
    trajectory = q(1:3);
    
    % DWA主循环
    for iter = 1:500
        % 计算动态窗口（修正函数输入）
        [v_window, omega_window] = calcDynamicWindow(q, robot);
        
        % 采样速度评估轨迹（逻辑不变）
        bestScore = -inf;
        bestV = 0;
        bestOmega = 0;
        
        for v = linspace(v_window(1), v_window(2), 10)
            for omega = linspace(omega_window(1), omega_window(2), 20)
                % 预测轨迹时传入完整状态 [x,y,theta,v,omega]
                traj = predictTrajectory(q, v, omega, 0.5, 10); %此处修改步长和预测时间
                if checkCollision(traj, Obs, robot.Radius)
                    continue;
                end
               

                % 评分函数（逻辑不变）
%                 headingScore = 10 * (pi - abs(atan2(Goal(2)-traj(end,2), Goal(1)-traj(end,1)) - traj(end,3)));
%                 distScore = 5 * minDistanceToObs(traj, Obs);
%                 speedScore = 3 * v;
%                 headingScore = 3 * (pi - abs(atan2(Goal(2)-traj(end,2), Goal(1)-traj(end,1)) - traj(end,3)));
                theta_target = atan2(Goal(2)-traj(end,2), Goal(1)-traj(end,1));
                theta_current = traj(end,3);
                angle_diff = mod(theta_target - theta_current + pi, 2*pi) - pi; % 确保角度差范围在 [-π, π]
                headingScore = 10 * (pi - abs(angle_diff)); 
                distScore = 2 * minDistanceToObs(traj, Obs);
                speedScore = 3 * v;
                goalDistanceScore = 12 * norm(traj(end,1:2) - Goal); % 终点越远，扣分越多

                totalScore = headingScore - distScore + speedScore - goalDistanceScore;

                if totalScore > bestScore
                    bestScore = totalScore;
                    bestV = v;
                    bestOmega = omega;
                end
            end
        end
        
        % 更新状态（传递线速度和角速度到运动模型）
        q = motionModel(q, bestV, bestOmega, 0.5); % 此处也有步长
        trajectory = [trajectory; q(1:3)];
        
        % 终止条件
        if norm(q(1:2) - Goal) < 1
            break;
        end
    end
    
%     % 绘制轨迹（只画位置）
%     plot(trajectory(:,1), trajectory(:,2), 'm-', 'LineWidth', 1.5);
%     hold on;
end

%% 动态窗口计算修正（输入 q 为 [x,y,theta,v,omega]）
function [v_window, omega_window] = calcDynamicWindow(q, robot)
    % 当前速度 v, omega 来自状态 q(4), q(5)
    v_min = max(robot.MinSpeed, q(4) - robot.MaxAccel * 0.1);
    v_max = min(robot.MaxSpeed, q(4) + robot.MaxAccel * 0.1);
    v_window = [v_min, v_max];
    
    omega_min = max(robot.MinOmega, q(5) - robot.MaxDomega * 0.1);
    omega_max = min(robot.MaxOmega, q(5) + robot.MaxDomega * 0.1);
    omega_window = [omega_min, omega_max];
end

%% 运动模型修正（更新速度和角速度）
function q_next = motionModel(q, v_new, omega_new, dt)
    % q = [x, y, theta, v_prev, omega_prev]
    v_prev = q(4);
    omega_prev = q(5);
    
    % 应用新的速度
    theta_new = q(3) + omega_new * dt;
    x_new = q(1) + v_new * cos(theta_new) * dt;
    y_new = q(2) + v_new * sin(theta_new) * dt;
    
    % 更新后的状态（包含新速度和角速度）
    q_next = [x_new, y_new, theta_new, v_new, omega_new];
end

%% 检查轨迹是否碰撞修正
function collision = checkCollision(traj, Obs, radius)
    collision = false;
    for i = 1:size(traj, 1)
        for j = 1:size(Obs, 1)
            if norm(traj(i, 1:2) - Obs(j, :)) < radius + 1  % 障碍物为2x2方块
                collision = true;
                return;
            end
        end
    end
end

%% 计算与单个障碍物的最小距离
function minDist = minDistanceToObs(traj, Obs)
    minDist = inf;
    for i = 1:size(traj, 1)
        for j = 1:size(Obs, 1)
            dist = norm(traj(i, 1:2) - Obs(j, :));
            if dist < minDist
                minDist = dist;
            end
        end
    end
end

%% 预测轨迹（修正 q 为 [x,y,theta,v,omega]）
function traj = predictTrajectory(q, v, omega, dt, predict_time)
    n_steps = predict_time / dt;
    traj = zeros(n_steps+1, 5);  % [x, y, theta, v, omega]
    traj(1,:) = q;
    
    for i = 2:size(traj, 1)
        traj(i,:) = motionModel(traj(i-1,:), v, omega, dt);
    end
end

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
        candidate = rand(1,2) .* map_size;
        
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

