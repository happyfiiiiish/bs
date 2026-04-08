clear;
close all;
clc;

%初值
X0=[8;5;3;0];
Y0=[6;1;0;8];
VX0=[1;2;3;4];
VY0=[5;6;7;8];
a = 1;
d00 = 1:6;
x=0:0.0001:1;
Vdx=0:0.0001:1;
for i = 1:10001
    Vdx(i) = Vd(x(i));
end
dVd = diff(Vdx);
% (239*(x - 1)*(x - 1/2)^2)/(240*((239*x)/240 + 1/240)^2) - ...
% (x - 1/2)^2/((239*x)/240 + 1/240) - ((2*x - 1)*(x - 1))/((239*x)/240 + 1/240) ...
% - (x - 1/2)^2/((239*x)/240 - 1) - (x*(2*x - 1))/((239*x)/240 - 1) + ...
% (239*x*(x - 1/2)^2)/(240*((239*x)/240 - 1)^2)

for i =1:3
    for j = (i+1):4
        d00(a) = sqrt((X0(i)-X0(j))^2+(Y0(i)-Y0(j))^2);
    end
end

%邻接矩阵
gamma=0.9;
A=[ 0 1 0 1;
    1 0 1 0;
    0 1 0 1;
    1 0 1 0
  ];

%利用Laplacian 行和为0构造D矩阵
D=diag(sum(A,2));
%利用定义求出Laplacian矩阵
L=D-A;
%u0初值
uX0=-(L*X0+gamma*L*VX0);
uY0=-(L*Y0+gamma*L*VY0);

%一致性算法
options = odeset('MaxStep', 1e-2, 'RelTol',1e-2,'AbsTol',1e-4);
[t,y] = ode45(@odefun,[0 5],[X0;Y0;VX0;VY0;uX0;uY0],options);
XX=y(:,1:4);
XY=y(:,5:8);
VX=y(:,9:12);
VY=y(:,13:16);
uX=y(:,17:20);
uY=y(:,21:24);

d = zeros(length(t),6);
for i =1:3
    for j = (i+1):4
        for k = 1:length(t)
            d(k,a) = sqrt((XX(k,i)-XX(k,j))^2+(XY(k,i)-XY(k,j))^2);
        end
        a = a+1;
    end
end

%画图部分
figure(1);
% plot3(t,XX,XY)
plot(XX,XY,'LineWidth',2)
grid on
title('多智能体系统位置变化曲线');
xlabel('x轴位置/m');
ylabel('y轴位置/m');
% xlabel('time');
% ylabel('status');
figure(4);
subplot(2,1,1)
plot(t,XX,'LineWidth',2)
grid on
title('各智能体x轴位置随时间变化曲线');
xlabel('时间/s');
ylabel('x轴位置/m');
subplot(2,1,2)
plot(t,XY,'LineWidth',2)
grid on
title('各智能体y轴位置随时间变化曲线');
xlabel('时间/s');
ylabel('y轴位置/m');

figure(5);
subplot(2,1,1)
plot(t,VX,'LineWidth',2)
grid on
title('各智能体x轴速度随时间变化曲线');
xlabel('时间s');
ylabel('x轴速度m/s');
subplot(2,1,2)
plot(t,VY,'LineWidth',2)
grid on
title('各智能体y轴速度随时间变化曲线');
xlabel('时间s');
ylabel('y轴速度m/s');

figure(2);
% plot(x,Vdx);
plot(x(1:10000),dVd)
grid on;

figure(3)
% subplot(2,1,1)
% plot(t,uX(:,1))
% hold on
% plot(t,uX(:,2))
% plot(t,uX(:,3))
% plot(t,uX(:,4))
% grid on;
% 
% subplot(2,1,2)
% plot(t,uY(:,1))
% hold on
% plot(t,uY(:,2))
% plot(t,uY(:,3))
% plot(t,uY(:,4))
% grid on;
subplot(2,1,1)
plot(t,uX,'LineWidth',2)
grid on
title('各智能体x轴加速度随时间变化曲线');
xlabel('时间s');
ylabel('x轴加速度m/s²');
subplot(2,1,2)
plot(t,uY,'LineWidth',2)
grid on
title('各智能体y轴加速度随时间变化曲线');
xlabel('时间s');
ylabel('y轴加速度m/s²');

%函数部分
function result = Vd(x)
    result = (((x-0.5).^2).*(1-x))/(x+(1-x)/240) ...
            +(x.*(x-0.5).^2/((1-x)+x/240));
end

function dydt = odefun(t,y)
dydt = zeros(24,1);% 指定dydt为微分方程变量的导数，dydt代表（x1，x2，x3，x4，v1，v2，v3，v4，u1，u2，u3，u4）^T的导数，y代表
% （x1，x2，x3，x4，v1，v2，v3，v4，u1，u2，u3，u4）^T ，x代表位置，v代表速度，u代表控制变量即加速度
A=[0 1 0 1;1 0 1 0;0 1 0 1;1 0 1 0];%邻接矩阵
D=diag(sum(A,2));%利用Laplacian 行和为0构造D矩阵
L=D-A;%利用算法求出Laplacian矩阵
B=[ 0 0 0 0;
    0 0 0 0;
    0 0 0 0;
    0 0 0 0
   ];
LL=[L B; B L];

gamma=0.9;

dydt(1:8)=y(9:16);%
dydt(9:16)=y(17:24);%-(L*y(1:4)+gamma*L*y(5:8));
dydt(17:24)=-(LL*y(9:16)+gamma*LL*y(17:24));
% dydt(17:24)=-

end

