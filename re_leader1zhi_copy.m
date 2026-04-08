% 示例调用
n = 5; % 车辆数量
alpha = 1; % 位置一致性增益
beta = 0.1; % 速度一致性增益
gamma = 0.5; % 跟随领航者速度增益
delta = 0.2; % 跟随领航者位置增益
tspan = [0 20]; % 时间区间
z0 = [0; 0; 1; 0; 2; 0; 3; 0; 4; 0]; % 初始位置和速度
A = [0 1 1 0 0; 1 0 1 1 0; 1 1 0 1 1; 0 1 1 0 1; 0 0 1 1 0]; % 邻接矩阵
max_speed_change = 0.2; % 领航者的最大速度变化范围
d = 0.5; % 期望间距

[t, z, qL, vL] = simulateUME(n, alpha, beta, gamma, delta, tspan, z0, A, max_speed_change, d);

% 绘制结果
figure;
subplot(2,1,1);
plot(t, z(:,1:n)); % 位置
title('Position over Time');
xlabel('Time (s)');
ylabel('Position (m)');
legend('qL', 'q1', 'q2', 'q3', 'q4');

subplot(2,1,2);
plot(t, z(:,n+1:end)); % 速度
title('Velocity over Time');
xlabel('Time (s)');
ylabel('Velocity (m/s)');
legend('vL', 'v1', 'v2', 'v3', 'v4');

% 绘制领航者的轨迹
figure;
plot(t, qL);
title('Leader Position over Time');
xlabel('Time (s)');
ylabel('Position (m)');

% 绘制跟随者的轨迹
figure;
plot(t, z(:,2:n));
title('Follower Positions over Time');
xlabel('Time (s)');
ylabel('Position (m)');
legend('q1', 'q2', 'q3', 'q4');


function [t, z, qL, vL] = simulateUME(n, alpha, beta, gamma, delta, tspan, z0, A, max_speed_change, d)
    % n: 车辆数量
    % alpha, beta: 位置和速度一致性增益
    % gamma, delta: 跟随领航者的位置和速度增益
    % tspan: 时间区间
    % z0: 初始状态 [q1, v1, q2, v2, ..., qn, vn]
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
    qL = z(:, 1);
    vL = z(:, n+1);

    % 提取跟随者的位置和速度
    q = z(:, 2:n);
    v = z(:, n+2:end);
end

function dzdt = myUMEODE(t, z, n, alpha, beta, gamma, delta, L, max_speed_change, d)
    % 提取所有智能体的位置和速度
    q = z(1:n);
    v = z(n+1:end);

    % 领航者的控制输入（随机生成）
    uL = max_speed_change * (2 * randn - 1);

    % 跟随者的控制输入
    u = zeros(n-1, 1);
    for i = 2:n
        sum_v = 0;
        sum_q = 0;
        for j = 1:n
            if L(i-1, j) == 1 % 检查是否相邻
                sum_v = sum_v + (v(i) - v(j));
                sum_q = sum_q + (q(i) - q(j));
            end
        end
        u(i-1) = -alpha * sum_v - beta * sum_q + gamma * (v(1) - v(i)) + delta * (q(1) - q(i));
    end

    % 将领航者的控制输入和跟随者的控制输入组合
    u = [uL; u];

    % 返回状态导数
    dzdt = [v; u];
end

