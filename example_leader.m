clear;
close all;
clc;
%初值
R=1;
d=0.5;
a=10;
%这p0没用
p0=[-5,2;-5,1.5;-5.7,1.5;-4.8,1;-6,1.1];
% p0=[5, 2;
%     4.8, 1.5;
%     5.5, 1.2;
%     4.7, 1;
%     6, 0.8];
vamp0=10*rand(5,1)-5;%随机数？？？
vang0=2*pi*rand(5,1);
% v0=[vamp0(1)*sin(vang0(1)),vamp0(1)*cos(vang0(1));
%     vamp0(2)*sin(vang0(2)),vamp0(2)*cos(vang0(2));
%     vamp0(3)*sin(vang0(3)),vamp0(3)*cos(vang0(3));
%     vamp0(4)*sin(vang0(4)),vamp0(4)*cos(vang0(4));
%     vamp0(5)*sin(vang0(5)),vamp0(5)*cos(vang0(5))];
v0=[0, 3*pi/40;
    0, 0;
    0, 0;
    0, 0;
    0, 0];
% v0=[0,3*pi/40;
%     vamp0(2)*sin(vang0(2)),vamp0(2)*cos(vang0(2));
%     vamp0(3)*sin(vang0(3)),vamp0(3)*cos(vang0(3));
%     vamp0(4)*sin(vang0(4)),vamp0(4)*cos(vang0(4));
%     vamp0(5)*sin(vang0(5)),vamp0(5)*cos(vang0(5))];

n=size(v0,1);%矩阵v0的行数
L0=zeros(n,n);%n行n列矩阵初始化

%根据距离构建邻接矩阵，以R为标准。
for i=1:n
    for j=1:n
        if i~=j
            if ((p0(i,1)-p0(j,1))^2+(p0(i,2)-p0(j,2))^2)<R^2
                L0(i,j)=1;
            end
        end
    end
end
%荣格库塔，和ode差不多？？？
%这里也要改初始位置
[T1,Y1]=runge_kutta(@fly1,[-5,-4.8,-5.5,-4.7,-6,v0(1,1),v0(2,1),v0(3,1),v0(4,1),v0(5,1), ...
    2,1.5,1.2,1,0.8,v0(1,2),v0(2,2),v0(3,2),v0(4,2),v0(5,2)],0.001,0,60);
[~,U] = cellfun(@fly1, num2cell(T1), num2cell(Y1,1),'uni',0);
u=cell2mat(U);
l=length(T1);
x=zeros(n,l);
L=zeros(n,n);
for i=1:n
    for j=1:n
        if i~=j
            if ((Y1(i,l)-Y1(j,l))^2+(Y1(i+10,l)-Y1(j+10,l))^2)<R^2
                L(i,j)=1;
            end
        end
    end
end
for i=1:n
    for j=1:l
        x(i,j)=sqrt((Y1(i,j)-Y1(1,j))^2+(Y1(i+10,j)-Y1(11,j))^2);
    end
end
figure(1)
plot(Y1(1,:),Y1(11,:),'k-','LineWidth',2);
hold on
plot(Y1(2,:),Y1(12,:),'r:','LineWidth',1);
plot(Y1(3,:),Y1(13,:),'g-.','LineWidth',1);
plot(Y1(4,:),Y1(14,:),'b--','LineWidth',1);
plot(Y1(5,:),Y1(15,:),'y-','LineWidth',1);
for i=1:n
    for j=1:n
        if i~=j
            if L(i,j)~=0
                plot([Y1(i,l);Y1(j,l)],[Y1(i+10,l);Y1(j+10,l)],'k');
            end
        end
    end
end
for i=1:n
    for j=1:n
        if i~=j
            if L0(i,j)~=0
                plot([Y1(i,1);Y1(j,1)],[Y1(i+10,1);Y1(j+10,1)],'k');
            end
        end
    end
end
scatter(Y1(1,1),Y1(11,1),80,'k','filled');
scatter(Y1(2,1),Y1(12,1),80,'r','filled');
scatter(Y1(3,1),Y1(13,1),80,'g','filled');
scatter(Y1(4,1),Y1(14,1),80,'b','filled');
scatter(Y1(5,1),Y1(15,1),80,'y','filled');
scatter(Y1(1,l),Y1(11,l),80,'k','filled');
scatter(Y1(2,l),Y1(12,l),80,'r','filled');
scatter(Y1(3,l),Y1(13,l),80,'g','filled');
scatter(Y1(4,l),Y1(14,l),80,'b','filled');
scatter(Y1(5,l),Y1(15,l),80,'y','filled');
xlabel('x/m');
ylabel('y/m');
legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
axis([-10,10,-10,10])
set(gca,'FontSize',20);
grid on;

figure(2)
plot(T1,Y1(6,:),'k',T1,Y1(7,:),'r',T1,Y1(8,:),'g',T1,Y1(9,:),'b',T1,Y1(10,:),'y');
% title('控制律下所有智能体的X轴速度曲线');
xlabel('时间/s');
ylabel('X轴速度 m/s');
legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);
axis([0,60,-1,1])

figure(3)
plot(T1,Y1(16,:),'k',T1,Y1(17,:),'r',T1,Y1(18,:),'g',T1,Y1(19,:),'b',T1,Y1(20,:),'y');
% title('控制律下所有智能体的Y轴速度曲线');
xlabel('时间/s');
ylabel('Y轴速度 m/s');
legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);
axis([0,60,-1,1])

figure(4)
plot(T1,x(1,:),'k',T1,x(2,:),'r',T1,x(3,:),'g',T1,x(4,:),'b',T1,x(5,:),'y');
% title('所有跟随者机器人与动态领航者机器人之间的相对位置演化曲线');
xlabel('时间/s');
ylabel('相对位置/m');
legend('跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);
axis([0,60,0,3])

figure(5)
plot(T1,u(2,:),'r',T1,u(3,:),'g',T1,u(4,:),'b',T1,u(5,:),'y');
% title('所有跟随者机器人与动态领航者机器人的x向输入');
xlabel('时间/s');
ylabel('x向输入/ m/s²');
legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);

figure(6)
plot(T1,u(7,:),'r',T1,u(8,:),'g',T1,u(9,:),'b',T1,u(10,:),'y');
xlabel('时间/s');
ylabel('y向输入/ m/s²');
legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);
% options=odeset('MAxStep',0.1);
% [T1,Y1]=ode45(@fly1,[0 60],[5,5,5.7,4.8,6,v0(1,1),v0(2,1),v0(3,1),v0(4,1),v0(5,1),2,1.5,1.5,4.8,6,v0(1,2),v0(2,2),v0(3,2),v0(4,2),v0(5,2),],options);
% figure(1)
% plot(Y1(:,1),Y1(:,11),Y1(:,2),Y1(:,12),Y1(:,3),Y1(:,13),Y1(:,4),Y1(:,14),Y1(:,5),Y1(:,15));
% figure(2)
% plot(T1,Y1(:,6),'k',T1,Y1(:,7),T1,Y1(:,8),T1,Y1(:,9),T1,Y1(:,10));
% figure(3)
% plot(T1,Y1(:,16),'k',T1,Y1(:,17),T1,Y1(:,18),T1,Y1(:,19),T1,Y1(:,20));

%控制律函数
function [dy,u]=fly1(t,y)
a=10;
n=5;
R=1;
d=0.5;
c1=9.7;
c2=9.7;
phimax=50.3;
% c1=25.12;
% c2=25.12;
% phimax=224.88;
% c1=28.2;
% c2=28.2;
% phimax=1271.8;
L=zeros(n,n);
V=zeros(n,n);
h=ones(5,1);
u=zeros(2*n,1);
dVx=zeros(5,5);
dVy=zeros(5,5);
    %计算势场函数x/y方向上的梯度？？？
    function [dVx,dVy]=grad(x1,y1,R,d,c1,c2,phimax)
        l=sqrt(x1^2+y1^2);
        if l<d
            dVx=-(((R - l)*(d - l)^2)/(((R - l)*d^2)/(c1 + phimax) + l) + (l*(d - l)^2)/(R - l + (l*(R - d)^2)/(c2 + phimax)))*x1/l;
            dVy=-(((R - l)*(d - l)^2)/(((R - l)*d^2)/(c1 + phimax) + l) + (l*(d - l)^2)/(R - l + (l*(R - d)^2)/(c2 + phimax)))*y1/l;
        else
            dVx=(((R - l)*(d - l)^2)/(((R - l)*d^2)/(c1 + phimax) + l) + (l*(d - l)^2)/(R - l + (l*(R - d)^2)/(c2 + phimax)))*x1/l;
            dVy=(((R - l)*(d - l)^2)/(((R - l)*d^2)/(c1 + phimax) + l) + (l*(d - l)^2)/(R - l + (l*(R - d)^2)/(c2 + phimax)))*y1/l;
        end
%         if l<d
%             dVx=-((239*(l - 1)*(l - 1/2)^2)/(240*((239*l)/240 + 1/240)^2) - (l - 1/2)^2/((239*l)/240 + 1/240) - ((2*l - 1)*(l - 1))/((239*l)/240 + 1/240) - (l - 1/2)^2/((239*l)/240 - 1) - (l*(2*l - 1))/((239*l)/240 - 1) + (239*l*(l - 1/2)^2)/(240*((239*l)/240 - 1)^2));
%             dVy=-((239*(l - 1)*(l - 1/2)^2)/(240*((239*l)/240 + 1/240)^2) - (l - 1/2)^2/((239*l)/240 + 1/240) - ((2*l - 1)*(l - 1))/((239*l)/240 + 1/240) - (l - 1/2)^2/((239*l)/240 - 1) - (l*(2*l - 1))/((239*l)/240 - 1) + (239*l*(l - 1/2)^2)/(240*((239*l)/240 - 1)^2));
%         else
%             dVx=(239*(l - 1)*(l - 1/2)^2)/(240*((239*l)/240 + 1/240)^2) - (l - 1/2)^2/((239*l)/240 + 1/240) - ((2*l - 1)*(l - 1))/((239*l)/240 + 1/240) - (l - 1/2)^2/((239*l)/240 - 1) - (l*(2*l - 1))/((239*l)/240 - 1) + (239*l*(l - 1/2)^2)/(240*((239*l)/240 - 1)^2);
%             dVy=(239*(l - 1)*(l - 1/2)^2)/(240*((239*l)/240 + 1/240)^2) - (l - 1/2)^2/((239*l)/240 + 1/240) - ((2*l - 1)*(l - 1))/((239*l)/240 + 1/240) - (l - 1/2)^2/((239*l)/240 - 1) - (l*(2*l - 1))/((239*l)/240 - 1) + (239*l*(l - 1/2)^2)/(240*((239*l)/240 - 1)^2);
%         end
    end

%准备计算u
for i=1:n
    for j=1:n
        if i~=j
            l=sqrt((y(i)-y(j))^2+(y(i+10)-y(j+10))^2);
            if l<R
                L(i,j)=1;%更新邻接矩阵（why？为了画图吗）
                V(i,j)=(l-d)^2*(R-l)/(l+d^2*(R-l)/(c1+phimax))+l*(l-d)^2/((R-l)+l*(R-d)^2/(c2+phimax));
                [dVx(i,j),dVy(i,j)]=grad(y(i)-y(j),y(i+10)-y(j+10),R,d,c1,c2,phimax);%x,y方向上的梯度
            end
        end
    end
end
%预分配内存
sum1x=zeros(1,n-1);
sum1y=zeros(1,n-1);
sum2x=zeros(1,n-1);
sum2y=zeros(1,n-1);
sum3x=zeros(1,n-1);
sum3y=zeros(1,n-1);

sum4x=zeros(1,n);
sum4y=zeros(1,n);
sum5x=zeros(1,n);
sum5y=zeros(1,n);

for i=2:n
    if L(i,1)~=0
        h(i)=0;%设h
    end
    %求和设初值 五个求和符号
    sum1x(i)=0;
    sum1y(i)=0;
    sum2x(i)=0;
    sum2y(i)=0;
    sum3x(i)=0;
    sum3y(i)=0;
    for j=1:n
        if j~=1
            if L(i,j)~=0
                sum1x(i)=sum1x(i)+dVx(i,j);
                sum1y(i)=sum1y(i)+dVy(i,j);
            end
        end
        sum4x(j)=0;
        sum4y(j)=0;
        sum5x(j)=0;
        sum5y(j)=0;
        if L(i,j)~=0
            for k=2:n
                if L(i,k)~=0
                    sum4x(j)=sum4x(j)+L(i,k)*(y(i+5)-y(k+5));
                    sum4y(j)=sum4y(j)+L(i,k)*(y(i+15)-y(k+15));
                end
                if L(j,k)~=0
                    sum5x(j)=sum5x(j)+L(j,k)*(y(j+5)-y(k+5));
                    sum5y(j)=sum5y(j)+L(j,k)*(y(j+15)-y(k+15));
                end
            end
            sum2x(i)=sum2x(i)+L(i,j)*sign(sum4x(j)+h(i)*(y(i+5)-y(6)));
            sum2y(i)=sum2y(i)+L(i,j)*sign(sum4y(j)+h(i)*(y(i+15)-y(16)));
            sum3x(i)=sum3x(i)+L(i,j)*sign(sum5x(j)+h(j)*(y(j+5)-y(6)));
            sum3y(i)=sum3y(i)+L(i,j)*sign(sum5y(j)+h(j)*(y(j+15)-y(16)));
        end
    end
end

%可以合并一下
dy(1)=y(6);
dy(2)=y(7);
dy(3)=y(8);
dy(4)=y(9);
dy(5)=y(10);
% dy(6)=0;
% dy(6)=3*pi^2/1600*cos(pi*(t)/40);%领航者速度轨迹x?受力
dy(6)=5*pi^2/1600*cos(pi*(t)/45);
for i=2:n
    dy(i+5)=-sum1x(i)-a*sum2x(i)+a*sum3x(i)-h(i)*dVx(i,1);
    u(i)=dy(i+5);%u加速度x
end
dy(11)=y(16);
dy(12)=y(17);
dy(13)=y(18);
dy(14)=y(19);
dy(15)=y(20);
% dy(16)=0;
dy(16)=-3*pi^2/1600*sin(pi*(t)/40);%领航者速度轨迹y
for i=2:n
    dy(i+15)=-sum1y(i)-a*sum2y(i)+a*sum3y(i)-h(i)*dVy(i,1);
    u(i+5)=dy(i+15);%u加速度y
end
dy=dy';%这是什么？一个表示的符号，防bug
end
function [x,y]=runge_kutta(ufunc,y0,h,a,b)
n=floor((b-a)/h);       %步数
x=zeros(1,n+1);
vmax=2/sqrt(2);         %最大速度
x(1)=a;                 %时间起点
y(:,1)=y0;              %赋初值，可以是向量，但是要注意维数
for i=1:n               %龙格库塔方法进行数值求解    
    x(i+1)=x(i)+h;    
    k1=ufunc(x(i),y(:,i));  
    k2=ufunc(x(i)+h/2,y(:,i)+h*k1/2);    
    k3=ufunc(x(i)+h/2,y(:,i)+h*k2/2);   
    k4=ufunc(x(i)+h,y(:,i)+h*k3);   
    y(:,i+1)=y(:,i)+h*(k1+2*k2+2*k3+k4)/6;
    for j=6:10
        if y(j,i+1)>vmax
            y(j,i+1)=vmax;
        else 
            if y(j,i+1)<-vmax
                y(j,i+1)=-vmax;
            end
        end
    end%限制速度
    for j=16:20
        if y(j,i+1)>vmax
            y(j,i+1)=vmax;
        else 
            if y(j,i+1)<-vmax
                y(j,i+1)=-vmax;
            end
        end%限制速度
    end
end
end