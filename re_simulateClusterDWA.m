%% 主程序入口
clear; clc; close all;
% --- 参数设置 ---
n = 5;                  % 车辆数量
alpha = 1;              
beta = 0.1;             
gamma = 0.3;            
delta = 0.5;            
tspan = [0 50];         
map_size = [100, 100];  
% --- 初始化状态（修复点1：确保每个机器人5个参数，共25个）---
z0 = [5,   5,   0, 0, 0,...     % Leader: x=5,y=5,θ=0,v=0,ω=0
       10, 10,  0, 0, 0,...     % Follower 1
       15, 15,  0, 0, 0,...     % Follower 2
       20, 20,  0, 0, 0,...     % Follower 3
       25, 25,  pi/4, 1, 0];    % Follower 4
% --- 邻接矩阵 ---
A = [0 1 1 0 0; 
     1 0 1 1 0; 
     1 1 0 1 1; 
     0 1 1 0 1; 
     0 0 1 1 0]; 
% --- 机器人参数 ---
robot_params.LeaderID = 5;
robot_params.Radius = 2;       
robot_params.MaxSpeed = 3.0;   
robot_params.MaxOmega = 45*pi/180; 

% --- 生成障碍物（修复点2：确认生成的是 N×2 矩阵）---
% 将z0转换为n行5列的矩阵
state_matrix = reshape(z0, 5, [])'; % 转置为n行5列
% 提取前两列（x和y坐标）
init_positions = state_matrix(:, 1:2);
    
% 调用改进的障碍物生成函数
map_size = [100, 100];
num_obs = 1;
min_spacing = 8;          % 障碍物间最小间距
agent_radius = 2;         % 从机器人参数中获取
obstacle_radius = 1.5;    % 略大于实际物理尺寸，保证安全余量
Obs = generate_random_obstacles(map_size, num_obs, min_spacing, init_positions, agent_radius, obstacle_radius);
disp(['障碍物维度验证: ', num2str(size(Obs))]); % 应显示 50 2
Goal = [90, 90];

% --- 运行仿真 ---
[t, z] = simulateClusterDWA(n, alpha, beta, gamma, delta, tspan, z0, A, robot_params, Obs, Goal);
% % --- 动态绘制 ---
% figure; hold on;
% scatter(init_positions(:,1), init_positions(:,2), 100, 'g', 'filled'); % 绘制智能体初始位置
% scatter(Obs(:,1), Obs(:,2), 50, 'r', 'filled'); 
% axis([0 map_size(1) 0 map_size(2)]);
% 
% animateCluster(z, Obs, map_size, robot_params.Radius);
animateCluster(z, Obs, map_size, robot_params.Radius, init_positions);

%% 集群控制器（关键修正点3：修改碰撞检测函数）
function [t, z] = simulateClusterDWA(n, alpha, beta, gamma, delta, tspan, z0, A, robot, Obs, Goal)
    G = graph(A);
    L = laplacian(G);
    
    % 校验初始状态长度
    if numel(z0) ~= 5*n
        error('初始状态错误: 要求维度 = %d，当前维度 = %d', 5*n, numel(z0));
    end
    
    odefun = @(t,z) clusterODE(t, z, n, L, alpha, beta, gamma, delta, robot, Obs, Goal); 
    [t, z] = ode45(odefun, tspan, z0(:));
end


function dzdt = clusterODE(t, z, n, L, alpha, beta, gamma, delta, robot, Obs, Goal)
    state = reshape(z, 5, [])'; 
    dzdt = zeros(5*n, 1);
    
    for i = 1:n
        x = state(i,1); y = state(i,2); theta = state(i,3); 
        v = state(i,4); omega = state(i,5);
        
        % --- Leader DWA 路径规划（调用修复后的碰撞检测）---
        if i == robot.LeaderID
            [v_ref, omega_ref] = leaderDWA([x, y], theta, v, Obs, Goal, robot);
            u_v = delta * (v_ref - v);
            u_omega = gamma * (omega_ref - omega);
        else
            %---- 跟随者一致性控制 + 避障 ----
            % 计算邻居影响（位置和速度一致性）
            sum_v = 0;
            sum_q_x = 0;
            sum_q_y = 0;
            neighbors = find(L(i, :) ~= 0);
            for j = neighbors
                sum_v = sum_v + (v - state(j, 4));
                sum_q_x = sum_q_x + (x - state(j, 1));
                sum_q_y = sum_q_y + (y - state(j, 2));
            end
            
            % 领航者牵引项
            q_leader = [state(robot.LeaderID, 1), state(robot.LeaderID, 2)];
            v_leader = state(robot.LeaderID, 4);
            u_leader_x = gamma * (q_leader(1) - x) + delta * (v_leader - v);
            u_leader_y = gamma * (q_leader(2) - y) + delta * (v_leader - v);
            
            % 本地避障修正（添加DWA修正量）
            [v_avoid, omega_avoid] = localDWA([x, y], theta, v, Obs, robot);
            
            % 综合控制律（笛卡尔坐标拆分）
            u_v = -beta * sum_v - alpha * sum_q_x/n + u_leader_x + 0.1*v_avoid;
            u_omega = -alpha * sum_q_y/n + u_leader_y;
        end
        
        % 动力学更新（此处需严格匹配状态变量的物理意义）
        new_v = v + u_v * 0.1;
        new_omega = omega + u_omega * 0.1;
        new_v = clamp(new_v, 0, robot.MaxSpeed);       % 速度限幅
        new_omega = clamp(new_omega, -robot.MaxOmega, robot.MaxOmega);
        
        % 更新导数向量（关键修复点：映射到正确的索引）
        dzdt(5*(i-1)+1) = new_v * cos(theta);          % dx/dt = v*cos(theta)
        dzdt(5*(i-1)+2) = new_v * sin(theta);          % dy/dt = v*sin(theta)
        dzdt(5*(i-1)+3) = new_omega;                   % d(theta)/dt = omega
        dzdt(5*(i-1)+4) = (new_v - v)/0.1;             % dv/dt （假设0.1秒控制周期）
        dzdt(5*(i-1)+5) = (new_omega - omega)/0.1;     % d(omega)/dt
    end
end

% 辅助函数：数值限幅
function val = clamp(val, min_val, max_val)
    val = max(min_val, min(val, max_val));
end

%% 领航者DWA避障规划（改编自原有代码）
function [bestV, bestOmega] = leaderDWA(q, theta, v, Obs, Goal, robot)
    % 预测时间窗口参数
    dt = 0.5; 
    predict_time = 3; 
    v_resolution = 0.2;
    robot.MaxAccel = 0.5;
    
    % 生成速度窗口
    v_min = max(0, v - robot.MaxAccel * dt);
    v_max = min(robot.MaxSpeed, v + robot.MaxAccel * dt);
    v_window = v_min : v_resolution : v_max;
    
    omega_min = max(-robot.MaxOmega, theta - pi/6);
    omega_max = min(robot.MaxOmega, theta + pi/6);
    omega_window = linspace(omega_min, omega_max, 20);
    
    % 轨迹评分
    bestScore = -inf;
    bestV = v;
    bestOmega = 0;
    
    for v_candidate = v_window
        for omega_candidate = omega_window
            traj = predictTrajectory([q, theta, v, omega_candidate], v_candidate, omega_candidate, dt, predict_time);
            if checkCollision(traj, Obs, robot.Radius)
                continue; 
            end
            
            % 评分函数（侧重目标方向）
            theta_target = atan2(Goal(2)-traj(end,2), Goal(1)-traj(end,1));
            angle_diff = mod(theta_target - traj(end,3) + pi, 2*pi) - pi;
            heading_score = 10 * (pi - abs(angle_diff));
            dist_score = 2 * minDistanceToObs(traj, Obs);
            speed_score = 3 * v_candidate;
            total_score = heading_score - dist_score + speed_score;
            
            if total_score > bestScore
                bestScore = total_score;
                bestV = v_candidate;
                bestOmega = omega_candidate;
            end
        end
    end
end

%% 跟随者本地避障DWA（简化版）
function [v_avoid, omega_avoid] = localDWA(q, theta, v, Obs, robot)
    dt = 0.3;
    predict_time = 2; 
    
    % 生成速度窗口
    v_min = max(0, v - 0.5*robot.MaxSpeed);
    v_max = min(robot.MaxSpeed, v + 0.5*robot.MaxSpeed);
    v_window = v_min : 0.2 : v_max;
    omega_window = linspace(-pi/6, pi/6, 10);
    
    bestScore = -inf;
    bestV_avoid = 0;
    bestOmega_avoid = 0;
    
    for v_candidate = v_window
        for omega_candidate = omega_window
            traj = predictTrajectory([q, theta, v, 0], v_candidate, omega_candidate, dt, predict_time);
            if checkCollision(traj, Obs, robot.Radius)
                continue; 
            end
            
            % 评分侧重安全距离
            min_dist = minDistanceToObs(traj, Obs);
            dist_score = 10 * min_dist;
            total_score = dist_score - 0.1*norm(traj(end,1:2)-q);
            
            if total_score > bestScore
                bestScore = total_score;
                bestV_avoid = v_candidate;
                bestOmega_avoid = omega_candidate;
            end
        end
    end
    v_avoid = bestV_avoid;
    omega_avoid = bestOmega_avoid;
end

%% 其余辅助函数（与提供的DWA代码相同）
function collision = checkCollision(traj, Obs, radius)
    % 输入: traj(M×2), Obs(N×2)
    % 输出: 布尔值（是否碰撞）
    
    if isempty(Obs)
        collision = false;
        return;
    end
    
    % 计算所有轨迹点与障碍物的最小距离
    distances = pdist2(traj(:,1:2), Obs);  % M×N 距离矩阵
    min_dist = min(distances(:));          % 全局最小距离
    
    collision = (min_dist < (radius + 1)); % 安全阈值判定
end

function traj = predictTrajectory(q_init, v, omega, dt, predict_time)
    steps = ceil(predict_time / dt);
    traj = zeros(steps+1, 4);  % [x, y, theta, v]
    traj(1,:) = [q_init(1:3), v];
    for i = 2:steps+1
        theta = traj(i-1,3) + omega * dt;
        x = traj(i-1,1) + v * cos(theta) * dt;
        y = traj(i-1,2) + v * sin(theta) * dt;
        traj(i,:) = [x, y, theta, v];
    end
end

%% 动态绘制机器人轨迹（新增函数）
function animateCluster(z, Obs, map_size, radius, init_positions)
    figure; hold on; axis equal;
    axis([0 map_size(1) 0 map_size(2)]);
    rectangle('Position', [0 0 map_size(1) map_size(2)], 'EdgeColor', 'k');
    
    % 绘制障碍物
    for i = 1:size(Obs,1)
        rectangle('Position', [Obs(i,1)-1, Obs(i,2)-1, 2, 2], 'FaceColor', [0.5 0.5 0.5]);
    end
    
    % 轨迹和机器人绘制
    n_robots = size(z,2)/5;
    colors = lines(n_robots);
    h_robots = gobjects(n_robots,1);
    h_trails = gobjects(n_robots,1);
    
    for i = 1:n_robots
        x = z(:,5*(i-1)+1);
        y = z(:,5*(i-1)+2);
        h_trails(i) = plot(x(1), y(1), 'Color', colors(i,:), 'LineWidth', 1.5);
        h_robots(i) = rectangle('Position', [x(1)-radius, y(1)-radius, 2*radius, 2*radius],...
            'Curvature',[1 1], 'FaceColor', colors(i,:), 'EdgeColor','k');
    end
    
    % 动画循环
    for k = 1:10:size(z,1)
        for i = 1:n_robots
            x = z(k,5*(i-1)+1);
            y = z(k,5*(i-1)+2);
            set(h_robots(i), 'Position', [x-radius, y-radius, 2*radius, 2*radius]);
            set(h_trails(i), 'XData', z(1:k,5*(i-1)+1), 'YData', z(1:k,5*(i-1)+2));
        end
        drawnow;
    end
end

%% 生成不覆盖智能体初始位置的随机障碍物
function Obs = generate_random_obstacles(map_size, num_obs, min_spacing, init_positions, agent_radius, obstacle_radius)
    % 
    % 输入参数:
    %   map_size        - 地图范围 [x_max, y_max]
    %   num_obs         - 障碍物数量
    %   min_spacing     - 障碍物间最小间距
    %   init_positions  - 智能体初始位置矩阵 (n×2)，每行为[x,y]
    %   agent_radius    - 智能体的碰撞半径
    %   obstacle_radius - 障碍物影响半径（比如障碍物占地为2x2方块时，取1）
    % 输出:
    %   Obs             - 障碍物坐标矩阵 (num_obs×2)

    % 参数校验
    if (num_obs <= 0), Obs = []; return; end
    
    Obs = zeros(num_obs, 2);     % 存储最终的障碍物坐标
    count = 1;
    max_attempts = 1000;         % 每个障碍物最大生成尝试次数
    
    while count <= num_obs
        candidate = rand(1,2) .* map_size;  % 生成候选障碍物坐标
        
        % ----------- 碰撞检查条件 -----------
        valid = true; 
        
        % 1. 检查与已有障碍物的间距
        if count > 1
            d_obs = pdist2(candidate, Obs(1:count-1,:), 'euclidean');
            if any(d_obs < min_spacing)
                valid = false;
            end
        end
        
        % 2. 检查与智能体初始位置的间距（仅在提供了init_positions时）
        if valid && exist('init_positions', 'var') && ~isempty(init_positions)
            d_agent = pdist2(candidate, init_positions, 'euclidean');
            safe_dist = obstacle_radius + agent_radius; 
            if any(d_agent < safe_dist)
                valid = false;
            end
        end
        
        % ----------- 保存有效障碍物 -----------
        if valid
            Obs(count, :) = candidate;
            count = count + 1;
        else
            % 防止无限循环
            max_attempts = max_attempts - 1;
            if max_attempts <= 0
                warning('无法生成指定数量的障碍物，已提前终止');
                break;
            end
        end
    end
    
    Obs = Obs(1:count-1, :);  % 裁剪未初始化的部分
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
