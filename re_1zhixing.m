% 示例调用
n = 5; % 车辆数量
alpha = 0.5; % 初始速度增益
beta = 0.1; % 初始位置增益
tspan = [0 50]; % 时间区间
z0 = [0; 1; 2; 3; 4; 0; 0; 0; 0; 0]; % 初始位置和速度
A = [0 1 1 0 0; 1 0 1 1 0; 1 1 0 1 1; 0 1 1 0 1; 0 0 1 1 0]; % 邻接矩阵
% 将邻接矩阵转换为图对象
G = graph(A);
% 计算拉普拉斯矩阵
L = laplacian(G); % 拉普拉斯矩阵

[t, z] = simulateUME(n, alpha, beta, tspan, z0, L);

% 绘制结果
figure;
subplot(2,1,1);
plot(t, z(:,1:n)); % 位置
title('Position over Time');
xlabel('Time (s)');
ylabel('Position (m)');

subplot(2,1,2);
plot(t, z(:,n+1:end)); % 速度
title('Velocity over Time');
xlabel('Time (s)');
ylabel('Velocity (m/s)');


function [t, z] = simulateUME(n, alpha, beta, tspan, z0, L)
    % n: 车辆数量
    % alpha, beta: 增益系数
    % tspan: 时间区间
    % z0: 初始状态 [x1, v1, x2, v2, ..., xn, vn]
    % L: 拉普拉斯矩阵

    % 定义微分方程
    odefun = @(t, z) myUMEODE(t, z, n, alpha, beta, L);
  
    % 调用ODE求解器
    [t, z] = ode45(odefun, tspan, z0);
end

function dzdt = myUMEODE(t, z, n, alpha, beta, L)
    % 提取位置和速度
    x = z(1:n);
    v = z(n+1:end);
  
    % 计算加速度
    u = -alpha * L * v - beta * L * x;
  
    % 返回状态导数
    dzdt = [v; u];
end

