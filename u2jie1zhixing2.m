clear;
close all;
clc;

%初值
X0=[8;5;3;0];
Y0=[6;1;0;8];
VX0=[1;2;3;4];
VY0=[5;6;7;8];
a = 1;
R = 10;
for i =1:3
    for j = (i+1):4
        d00(a) = sqrt((X0(i)-X0(j))^2+(Y0(i)-Y0(j))^2);
    end
end
e1 = min(d00);
e2 = R-0.01;
gamma=0.9;
%邻接矩阵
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

%计算有界势函数
a = 1;
d0 = 3;
c1 = 1;
c2 = 1;
faimax = 0;
for i = 2:4
    faimax = faimax + 0.5*((VX0(i)-VX0(1))^2+(VY0(i)-VY0(1))^2);
end 
Ve1 = (((e1-d0)^2)*(R-e1))/(e1+(d0^2*(R-e1))/(c1+faimax)) ...
            +(e1*(e1-d0)^2/((R-e1)+e1*(R-d0)^2/(c2+faimax)));
Ve2 = (((e2-d0)^2)*(R-e2))/(e2+(d0^2*(R-e2))/(c1+faimax)) ...
            +(e2*(e2-d0)^2/((R-e2)+e2*(R-d0)^2/(c2+faimax)));
Vmax = max(Ve1,Ve2);
faimax = faimax + length(X0)*(length(X0)+1)*Vmax/2;

for i =1:3
    for j = (i+1):4
        for k = 1:length(t)
            d(k,a) = sqrt((XX(k,i)-XX(k,j))^2+(XY(k,i)-XY(k,j))^2);
            Vd(k,a) = (((d(k,a)-d0)^2)*(R-d(k,a)))/(d(k,a)+(d0^2*(R-d(k,a)))/(c1+faimax)) ...
            +(d(k,a)*(d(k,a)-d0)^2/((R-d(k,a))+d(k,a)*(R-d0)^2/(c2+faimax)));
        end
        a = a+1;
    end
end


%画图部分
% subplot(3,1,1)
figure(1);
% h = animatedline('Color','b','LineWidth',2);
% h1 = animatedline('Color','r','LineWidth',2);
% h2 = animatedline('Color','g','LineWidth',2);
% h3 = animatedline('LineWidth',2);
% axis([0,20,0,40])

% for k = 1:length(t)
%     addpoints(h,XX(k,1),XY(k,1));
%     addpoints(h1,XX(k,2),XY(k,2));
%     addpoints(h2,XX(k,3),XY(k,3));
%     addpoints(h3,XX(k,4),XY(k,4));
%     drawnow
% end

plot3(t,XX,XY)
grid on
title('status diagram');
% xlabel('status-x');
% ylabel('status-y');
xlabel('time');
ylabel('status');

figure(2);
% subplot(3,1,2)
plot3(t,VX,VY)
title('velocity diagram');
xlabel('time');
ylabel('velocity');
grid on;

figure(3)
% subplot(3,1,3)
plot3(t,uX,uY)
title('acc diagram');
xlabel('time');
ylabel('u');
grid on;

%每两个车的距离
figure(4)
subplot(3,2,1)
plot(t,d(:,1))
grid on
subplot(3,2,2)
plot(t,d(:,2))
grid on
subplot(3,2,3)
plot(t,d(:,3))
grid on
subplot(3,2,4)
plot(t,d(:,4))
grid on
subplot(3,2,5)
plot(t,d(:,5))
grid on
subplot(3,2,6)
plot(t,d(:,6))
grid on

figure(5)%各智能体之间的势场函数
subplot(3,2,1)
plot(d(:,1),Vd(:,1),'LineWidth',2)
grid on
title('智能体1与智能体2间的势场函数曲线');
xlabel('距离||x12||/m');
ylabel('V12(||x12||/ J/Kg');
set(gca,'FontSize',18);
subplot(3,2,2)
plot(d(:,2),Vd(:,2),'LineWidth',2)
grid on
title('智能体1与智能体3间的势场函数曲线');
xlabel('距离||x13||/m');
ylabel('V13(||x13||/ J/Kg');
set(gca,'FontSize',18);
subplot(3,2,3)
plot(d(:,3),Vd(:,3),'LineWidth',2)
grid on
title('智能体1与智能体4间的势场函数曲线');
xlabel('距离||x14||/m');
ylabel('V14(||x14||/ J/Kg');
set(gca,'FontSize',18);
subplot(3,2,4)
plot(d(:,4),Vd(:,4),'LineWidth',2)
grid on
title('智能体2与智能体3间的势场函数曲线');
xlabel('距离||x23||/m');
ylabel('V23(||x23||/ J/Kg');
set(gca,'FontSize',18);
subplot(3,2,5)
plot(d(:,5),Vd(:,5),'LineWidth',2)
grid on
title('智能体2与智能体4间的势场函数曲线');
xlabel('距离||x24||/m');
ylabel('V24(||x24||/ J/Kg');
set(gca,'FontSize',18);
subplot(3,2,6)
plot(d(:,6),Vd(:,6),'LineWidth',2)
grid on
title('智能体3与智能体4间的势场函数曲线');
xlabel('距离||x34||/m');
ylabel('V34(||x34||/ J/Kg');
set(gca,'FontSize',18);

figure(6)
subplot(2,1,1)
plot(t,XX(:,1),'--',t,XX(:,2),'-',t,XX(:,3),':',t,XX(:,4),'-.','LineWidth',2)
legend('智能体1','智能体2','智能体3','智能体4')
grid on
xlabel('时间t/s');
ylabel('x向距离/m');
yticks(0:2:20);
set(gca,'FontSize',18);
subplot(2,1,2)
plot(t,XY(:,1),'--',t,XY(:,2),'-',t,XY(:,3),':',t,XY(:,4),'-.','LineWidth',2)
legend('智能体1','智能体2','智能体3','智能体4')
grid on
xlabel('时间t/s');
ylabel('y向距离/m');
yticks(0:5:40);
set(gca,'FontSize',18);

figure(7)
subplot(2,1,1)
yticks(-1:1:6);
plot(t,VX(:,1),'--',t,VX(:,2),'-',t,VX(:,3),':',t,VX(:,4),'-.','LineWidth',2)
legend('智能体1','智能体2','智能体3','智能体4')
grid on
xlabel('时间t/s');
ylabel('x向速度 m/s');
set(gca,'FontSize',18);
subplot(2,1,2)
plot(t,VY(:,1),'--',t,VY(:,2),'-',t,VY(:,3),':',t,VY(:,4),'-.','LineWidth',2)
legend('智能体1','智能体2','智能体3','智能体4')
grid on
xlabel('时间t/s');
ylabel('y向速度 m/s');
yticks(0:1:10);
set(gca,'FontSize',18);

figure(8)
subplot(2,1,1)
% yticks(-1:1:6);
plot(t,uX(:,1),'--',t,uX(:,2),'-',t,uX(:,3),':',t,uX(:,4),'-.','LineWidth',2)
legend('智能体1','智能体2','智能体3','智能体4')
grid on
xlabel('时间t/s');
ylabel('x向加速度 m/s²');
set(gca,'FontSize',18);
subplot(2,1,2)
plot(t,uY(:,1),'--',t,uY(:,2),'-',t,uY(:,3),':',t,uY(:,4),'-.','LineWidth',2)
legend('智能体1','智能体2','智能体3','智能体4')
grid on
xlabel('时间t/s');
ylabel('y向加速度 m/s²');
% yticks(0:1:10);
set(gca,'FontSize',18);


%函数部分（写的繁杂，可以改进）
% function result = Vd(d)
% %计算有界势函数
% a = 1;
% d0 = 3;
% c1 = 1;
% c2 = 1;
% faimax = 0;
% VX0=[1;2;3;4];
% VY0=[5;6;7;8];
% for i = 2:4
%     faimax = faimax + 0.5*((VX0(i)-VX0(1))^2+(VY0(i)-VY0(1))^2);
% end 
% Ve1 = (((e1-d0)^2)*(R-e1))/(e1+(d0^2*(R-e1))/(c1+faimax)) ...
%             +(e1*(e1-d0)^2/((R-e1)+e1*(R-d0)^2/(c2+faimax)));
% Ve2 = (((e2-d0)^2)*(R-e2))/(e2+(d0^2*(R-e2))/(c1+faimax)) ...
%             +(e2*(e2-d0)^2/((R-e2)+e2*(R-d0)^2/(c2+faimax)));
% Vmax = max(Ve1,Ve2);
% faimax = faimax + length(X0)*(length(X0)+1)*Vmax/2;
% 
% for i =1:3
%     for j = (i+1):4
%         for k = 1:length(t)
%             d(k,a) = sqrt((XX(k,i)-XX(k,j))^2+(XY(k,i)-XY(k,j))^2);
%             Vd(k,a) = (((d(k,a)-d0)^2)*(R-d(k,a)))/(d(k,a)+(d0^2*(R-d(k,a)))/(c1+faimax)) ...
%             +(d(k,a)*(d(k,a)-d0)^2/((R-d(k,a))+d(k,a)*(R-d0)^2/(c2+faimax)));
%         end
%         a = a+1;
%     end
% end
% end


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
%dydt(17:24)=diff(Vd(:,1))./diff(t);
end
