clear;
% 示例调用
% 注意ode45部分的代码使用！！！
% 注意ode45部分的代码使用！！！
% 注意ode45部分的代码使用！！！
n = 5; % 车辆数量
alpha = 0.5; % 位置一致性增益
beta = 0.3; % 速度一致性增益
gamma = 1; % 跟随领航者速度增益
delta = 0.8; % 跟随领航者位置增益
% alpha = 5; % 位置一致性增益
% beta = 1; % 速度一致性增益
% gamma = 5; % 跟随领航者速度增益
% delta = 1; % 跟随领航者位置增益
tspan = [0 50]; % 时间区间

% 初始状态 [q1_x, q1_y, v1_x, v1_y, q2_x, q2_y, v2_x, v2_y, ..., qn_x, qn_y, vn_x, vn_y]
z0 = [0; 0; -0.1; 0.1; % 领航者初始位置和速度
      1; 2; 0; 0; % 跟随者1初始位置和速度
      2; 4; 0; 0; % 跟随者2初始位置和速度
      3; 6; 0; 0; % 跟随者3初始位置和速度
      4; 8; 0; 0]; % 跟随者4初始位置和速度

% 邻接矩阵
A = [0 1 1 0 1; 
     1 0 1 1 0; 
     1 1 0 1 1; 
     0 1 1 0 1; 
     1 0 1 1 0]; % 智能体之间的连接关系

max_speed_change = 0.2; % 领航者的最大速度变化范围
d = 0.5; % 期望间距

[t, z, qL, vL] = simulateUME(n, alpha, beta, gamma, delta, tspan, z0, A, max_speed_change, d);


% 绘制轨迹
figure;
hold on;
grid on;
colors = parula(n-1); % 生成不同颜色的蓝色

% 领航者的轨迹
h_all = plot(qL(:, 1), qL(:, 2), 'r', 'LineWidth', 2);
scatter(qL(1, 1), qL(1, 2), 'r', 'filled');
text(qL(1, 1), qL(1, 2), 'Leader', 'Color', 'r', 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'right');

% 跟随者的轨迹
% h_followers = [];
for i = 2:n
    qi_x = z(:, 4*i-3);
    qi_y = z(:, 4*i-2);
    h = plot(qi_x, qi_y, 'Color', colors(i-1,:), 'LineWidth', 2);
    scatter(qi_x(1), qi_y(1), [], colors(i-1,:), 'filled');
    text(qi_x(1), qi_y(1), sprintf('Follower %d', i-1), 'Color', colors(i-1,:), 'VerticalAlignment', 'bottom', 'HorizontalAlignment', 'right');
    h_all = [h_all; h];  %#ok<AGROW> % 存储 plot 句柄
end
% 设置图例
% legend(h_all, 'Leader', sprintfc('Follower %d', 1:n-1));

legend_labels = [{'Leader'}, arrayfun(@(x) sprintf('Follower %d',x), 1:n-1, 'UniformOutput', false)];
legend(h_all, legend_labels);  % 确保句柄和标签一一对

title('2D Trajectories of Leader and Followers');
xlabel('X Position (m)');
ylabel('Y Position (m)');
hold off;


% 绘制每个智能体的位置随时间变化
figure;
subplot(2,1,1);
plot(t, z(:, 1:4:end-1)); % 位置
title('Position over Time');
xlabel('Time (s)');
ylabel('Position (m)');
legend('qL_x', 'q1_x', 'q2_x', 'q3_x', 'q4_x');

subplot(2,1,2);
plot(t, z(:, 2:4:end)); % 速度
title('Velocity over Time');
xlabel('Time (s)');
ylabel('Velocity (m/s)');
legend('vL_x', 'v1_x', 'v2_x', 'v3_x', 'v4_x');

function [t, z, qL, vL] = simulateUME(n, alpha, beta, gamma, delta, tspan, z0, A, max_speed_change, d)
    % n: 车辆数量
    % alpha, beta: 位置和速度一致性增益
    % gamma, delta: 跟随领航者的位置和速度增益
    % tspan: 时间区间
    % z0: 初始状态 [q1_x, q1_y, v1_x, v1_y, q2_x, q2_y, v2_x, v2_y, ..., qn_x, qn_y, vn_x, vn_y]
    % A: 邻接矩阵
    % max_speed_change: 领航者的最大速度变化范围
    % d: 期望间距

    % 将邻接矩阵转换为图对象
    G = graph(A);
    
    % 计算拉普拉斯矩阵
    L = laplacian(G);

    % 定义微分方程
    odefun = @(t, z) myUMEODE(t, z, n, alpha, beta, gamma, delta, L, max_speed_change, d);
    
    % 调用ODE求解器
    [t, z] = ode45(odefun, tspan, z0);

    % 提取领航者的位置和速度
    qL = z(:, 1:2);
    vL = z(:, 3:4);

    % 提取跟随者的位置和速度
%     q = z(:, 5:2:end-1); % 提取跟随者的位置 [q1_x, q1_y, q2_x, q2_y, ..., qn_x, qn_y]
%     v = z(:, 6:2:end); % 提取跟随者的速度 [v1_x, v1_y, v2_x, v2_y, ..., vn_x, vn_y]
end


function dzdt = myUMEODE(t, z, n, alpha, beta, gamma, delta, L, max_speed_change, d)
    % 提取所有智能体的位置和速度
    q_x = z(1:4:4*n); % 提取所有智能体的位置 [q1_x, q1_y, q2_x, q2_y, ..., qn_x, qn_y]
    q_y = z(2:4:4*n);
    v_x = z(3:4:4*n); % 提取所有智能体的速度 [v1_x, v1_y, v2_x, v2_y, ..., vn_x, vn_y]
    v_y = z(4:4:4*n);

    % 重新排列 q 和 v 以便于索引
%     q = reshape(q, n, 2);
%     v = reshape(v, n, 2);

    % 领航者的控制输入（随机生成）
    % 跟随者的控制输入
    u = zeros(2 * n, 1);
    u(1) = max_speed_change * (2 * rand - 1);
    u(2) = max_speed_change * (2 * rand - 1);
%     u(1) = max_speed_change * sin(t);
%     u(2) = max_speed_change * cos(t);
    for i = 2:n
        sum_v_x = 0;
        sum_v_y = 0;
        sum_q_x = 0;
        sum_q_y = 0;
        for j = 1:n
            if L(i, j) == 1 % 检查是否相邻
                sum_v_x = sum_v_x + (v_x(i) - v_x(j));
                sum_v_y = sum_v_y + (v_y(i) - v_y(j));
                sum_q_x = sum_q_x + (q_x(i) - q_x(j));
                sum_q_y = sum_q_y + (q_y(i) - q_y(j));
            end
        end
        u(2*i-1) = -alpha * sum_v_x - beta * sum_q_x + gamma * (v_x(1) - v_x(i)) + delta * (q_x(1) - q_x(i));
        u(2*i) = -alpha * sum_v_y - beta * sum_q_y + gamma * (v_y(1) - v_y(i)) + delta * (q_y(1) - q_y(i));
    end

 % 返回状态导数
    dzdt=zeros(20,1);
    for k = 1:5
        dzdt(4*k-3)=v_x(k);
        dzdt(4*k-2)=v_y(k);
        dzdt(4*k-1)=u(2*k-1);
        dzdt(4*k)=u(2*k);
    end

   
end





