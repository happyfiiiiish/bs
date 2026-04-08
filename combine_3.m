clear;
close all;
clc;
%初值
R=1;
d=0.5;
a=10;
m=1;
%这p0有用
p0=[  -5,   2;
    -5.5, 1.8;
    -5.5, 1.2;
    -4.7, 1;
    -6,   0.8];
%-5,-4.8,-5.5,-4.7,-6,完成但是撞车
%2,1.5,1.2,1,0.8,
MyX = p0(1,1);                                    % 出发点位置
MyY = p0(1,2);

v0=[0, 0;
    0, 0;
    0, 0;
    0, 0;
    0, 0];

n=size(v0,1);%矩阵v0的行数
L0=zeros(n,n);%n行n列矩阵初始化

% 自定义障碍物
a1 = [10,12];                               % 障碍物
a2 = [95,95];
a3 = [35,60];
a4 = [50,45];
a5 = [70,85];
a6 = [85,70];
a7 = [60,60];
a8 = [88,102];
a9 = [48,56];
a10 = [45,70];


Obs = [a1;a2;a3;a4;a5;a6;a7;a8;a9;a10];     % 障碍物坐标矩阵
DesX = 100;                                 % 终点位置
DesY = 100;

%%根据距离构建邻接矩阵，以R为标准。
for i=1:n
    for j=1:n
        if i~=j
            if ((p0(i,1)-p0(j,1))^2+(p0(i,2)-p0(j,2))^2)<R^2
                L0(i,j)=1;
            end
        end
    end
end
%荣格库塔，比ode45多限速
%这里也要改初始位置
[T1,Y1]=runge_kutta(@fly1,[p0(1,1),p0(2,1),p0(3,1),p0(4,1),p0(5,1),v0(1,1),v0(2,1),v0(3,1),v0(4,1),v0(5,1), ...
    p0(1,2),p0(2,2),p0(3,2),p0(4,2),p0(5,2),v0(1,2),v0(2,2),v0(3,2),v0(4,2),v0(5,2)],0.001,0,150);
[~,U] = cellfun(@fly1, num2cell(T1), num2cell(Y1,1),'uni',0);
u=cell2mat(U);
l=length(T1);
x=zeros(n,l);   
L=zeros(n,n);
d=zeros(n*(n-1)/2,l);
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
for i =1:n-1
    for j = (i+1):n
        for k = 1:l
            d(m,k) = sqrt((Y1(i,k)-Y1(j,k))^2+(Y1(i+10,k)-Y1(j+10,k))^2);
        end
        m = m+1;
    end
end
figure(1)
hold on
set(gca,'Visible','on')
a = scatter(Obs(1:10,1)',Obs(1:10,2)','b','filled');
b = scatter(MyX,MyY,100,'g','filled');
c = scatter(DesX,DesY,100,'r','filled');
grid on
% title('集群运动轨迹')
xlabel("X/m");
y = ylabel("Y/m");
set(y,'Rotation',0);
xlim([-10,110]);
ylim([-10,110]);
plot(Y1(1,:),Y1(11,:),'k-','LineWidth',2);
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
%title('圆周轨迹跟踪下的领航跟随者群集运动仿真演化过程');
xlabel('x/m');
ylabel('y/m');
% legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
legend('智能体1','智能体2','智能体3','智能体4','智能体5');
% axis([-10,10,-10,10])
set(gca,'FontSize',18);

figure(2)
plot(T1,Y1(6,:),'k',T1,Y1(7,:),'r',T1,Y1(8,:),'g',T1,Y1(9,:),'b',T1,Y1(10,:),'y');
% title('控制律下所有智能体的X轴速度曲线');
xlabel('时间/s');
ylabel('X轴速度/ m/s');
% legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);
legend('智能体1','智能体2','智能体3','智能体4','智能体5');
% axis([0,60,-1,1])

figure(3)
plot(T1,Y1(16,:),'k',T1,Y1(17,:),'r',T1,Y1(18,:),'g',T1,Y1(19,:),'b',T1,Y1(20,:),'y');
% title('控制律下所有智能体的Y轴速度曲线');
xlabel('时间/s');
ylabel('Y轴速度/ m/s');
% legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);
legend('智能体1','智能体2','智能体3','智能体4','智能体5');
% axis([0,60,-1,1])

figure(4)
% plot(T1,x(1,:),'k',T1,x(2,:),'r',T1,x(3,:),'g',T1,x(4,:),'b',T1,x(5,:),'y');
% title('所有跟随者机器人与动态领航者机器人之间的相对位置演化曲线');
% title('所有跟随者机器人与动态领航者机器人之间的相对位置关系')
% title('所有智能体之间的相对位置关系')
% xlabel('时间/s');
% ylabel('相对位置/m');
% legend('跟随者1','跟随者2','跟随者3','跟随者4');
% % axis([0,60,0,3])

t=0:0.001:150;%随abh更改
for i=1:10
        subplot(5,2,i)
        plot(t,d(i,:),LineWidth=2)
        grid on
        xlabel('时间/s')
        ylabel('相对位置/m')
%         yticks(0:0.2:2)
        if(i==1)
%             title('领航者与跟随者1之间的相对位置关系')
            title('智能体1与智能体2之间的相对位置关系')

        end
        if(i==2)
%             title('领航者与跟随者2之间的相对位置关系')
            title('智能体1与智能体3之间的相对位置关系')
        end
        if(i==3)
%             title('领航者与跟随者3之间的相对位置关系')
            title('智能体1与智能体4之间的相对位置关系')
        end
        if(i==4)
%             title('领航者与跟随者4之间的相对位置关系')
            title('智能体1与智能体5之间的相对位置关系')
        end
        if(i==5)
%            title('跟随者1与跟随者2之间的相对位置关系')
           title('智能体2与智能体3之间的相对位置关系')
        end
        if(i==6)
%            title('跟随者1与跟随者3之间的相对位置关系')
           title('智能体2与智能体4之间的相对位置关系')
        end
        if(i==7)
%            title('跟随者1与跟随者4之间的相对位置关系')
           title('智能体2与智能体5之间的相对位置关系')
        end
        if(i==8)
%            title('跟随者2与跟随者3之间的相对位置关系')
           title('智能体3与智能体4之间的相对位置关系')
        end
        if(i==9)
%            title('跟随者2与跟随者4之间的相对位置关系')
          title('智能体3与智能体5之间的相对位置关系')
        end
        if(i==10)
%            title('跟随者3与跟随者4之间的相对位置关系')
           title('智能体4与智能体5之间的相对位置关系')
        end
        set(gca,'FontSize',14);
end


figure(5)
plot(T1,u(1,:),T1,u(2,:),'r',T1,u(3,:),'g',T1,u(4,:),'b',T1,u(5,:),'y');
% title('所有跟随者机器人与动态领航者机器人的x向输入');
% title('所有智能体的x向输入');
xlabel('时间/s');
ylabel('x向输入/ m/s²');
% legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);
legend('智能体1','智能体2','智能体3','智能体4','智能体5');

figure(6)
plot(T1,u(6,:),T1,u(7,:),'r',T1,u(8,:),'g',T1,u(9,:),'b',T1,u(10,:),'y');
% title('所有跟随者机器人与动态领航者机器人的y向输入');
% title('所有智能体的y向输入');
xlabel('时间/s');
ylabel('y向输入/ m/s²');
% legend('领航者','跟随者1','跟随者2','跟随者3','跟随者4');
set(gca,'FontSize',14);
legend('智能体1','智能体2','智能体3','智能体4','智能体5');


%控制律函数
function [dy,u]=fly1(t,y)
% 自定义障碍物
a1 = [10,12];                               % 障碍物
a2 = [95,95];
a3 = [35,60];
a4 = [50,45];
a5 = [70,85];
a6 = [85,70];
a7 = [60,60];
a8 = [88,102];
a9 = [48,56];
a10 = [45,70];



Obs = [a1;a2;a3;a4;a5;a6;a7;a8;a9;a10];     % 障碍物坐标矩阵
DesX = 100;                                 % 终点位置
DesY = 100;

% 改进方法下的超参数设置
Kaat = 0.5;                     % 引力尺度因子
Krep = 0.5;                   % 斥力尺度因子
P0 = 25;                        % 斥力作用范围
StepRate = 0.05;                % 步长
Epoch = 2000;                   % 最大迭代次数
de = 20;                        % 引力距离因子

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
    %计算势场函数x/y方向上的梯度
    function [dVx,dVy]=grad(x1,y1,R,d,c1,c2,phimax)
        l=sqrt(x1^2+y1^2);
        if l<d
            dVx=-(((R - l)*(d - l)^2)/(((R - l)*d^2)/(c1 + phimax) + l) + (l*(d - l)^2)/(R - l + (l*(R - d)^2)/(c2 + phimax)))*x1/l;
            dVy=-(((R - l)*(d - l)^2)/(((R - l)*d^2)/(c1 + phimax) + l) + (l*(d - l)^2)/(R - l + (l*(R - d)^2)/(c2 + phimax)))*y1/l;
        else
            dVx=(((R - l)*(d - l)^2)/(((R - l)*d^2)/(c1 + phimax) + l) + (l*(d - l)^2)/(R - l + (l*(R - d)^2)/(c2 + phimax)))*x1/l;
            dVy=(((R - l)*(d - l)^2)/(((R - l)*d^2)/(c1 + phimax) + l) + (l*(d - l)^2)/(R - l + (l*(R - d)^2)/(c2 + phimax)))*y1/l;
        end
    end

%准备计算u
for i=1:n
    for j=1:n
        if i~=j
            l=sqrt((y(i)-y(j))^2+(y(i+10)-y(j+10))^2);
            if l<R
                L(i,j)=1;%更新邻接矩阵                V(i,j)=(l-d)^2*(R-l)/(l+d^2*(R-l)/(c1+phimax))+l*(l-d)^2/((R-l)+l*(R-d)^2/(c2+phimax));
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
% dy(6)=3*pi^2/1600*cos(pi*(t)/40);%领航者速度轨迹x

dy(11)=y(16);
dy(12)=y(17);
dy(13)=y(18);
dy(14)=y(19);
dy(15)=y(20);
% dy(16)=0;
% dy(16)=-3*pi^2/1600*sin(pi*(t)/40);%领航者速度轨迹y

%领航者所受引力的大小
[FLax,FLay] = AttractiveImprove(y(1),DesX,y(11),DesY,Kaat,de); 
%跟随者所受引力的大小
Ff=zeros(4,2);
for i=2:5
    [Ff(i-1,1),Ff(i-1,2)] = AttractiveImprove(y(i),DesX,y(i+10),DesY,Kaat,de); 
end

%所受斥力大小
FLrx = zeros(1,10);
FLry = zeros(1,10);
obx = 1.2;
for i = 1:10
   [FLrx(1,i),FLry(1,i)] = RepulsiveImprove(y(1),y(11),Obs(i,1),Obs(i,2),DesX,DesY,Krep,P0);
   if([FLrx(1,i),FLry(1,i)]==[0,0])
       obx = obx - 0.1;
   end
end

%合力为引力大小加上障碍物斥力大小之和
FLxsum = FLax + sum(FLrx);
FLysum = FLay + sum(FLry);

%跟随者所受斥力大小及合力
FFrx = zeros(4,10);
FFry = zeros(4,10);
obxf = [1.2, 1.2, 1.2, 1.2];
FFxsum = zeros(1,4);
FFysum = zeros(1,4);
for i = 2:5
    for j = 1:10
       [FLrx(i-1,j),FLry(i-1,j)] = RepulsiveImprove(y(i),y(i+10),Obs(j,1),Obs(j,2),DesX,DesY,Krep,P0);
       if([FLrx(i-1,j),FLry(i-1,j)]==[0,0])
           obxf(i-1) = obxf(i-1) - 0.1;
       end
    end
    FFxsum(i-1) = Ff(i-1,1) + sum(FFrx(i-1,:));
    FFysum(i-1) = Ff(i-1,2) + sum(FFry(i-1,:));
end

% 增加结束距离判断
if ((y(1)-DesX)^2+(y(11)-DesY)^2) <15
%     temp=2*y(6)^2/abs(DesX-y(1));%加速度渐进
    temp=2*y(6)^2/abs(DesX-y(1));%+0.005*FLxsum;
%     temp=2*y(6)^2/15;
    if abs(temp)>80%加速度限制
        dy(6)=sign(temp)*80;
    else
        dy(6)=temp;
    end
    if y(6)>0
        dy(6)=-temp;
        u(1)=dy(6);
    else
        u(1)=dy(6);
    end

    for i=2:n
%         dy(i+5)=-sum1x(i)-a*sum2x(i)+a*sum3x(i)-h(i)*dVx(i,1);
        dy(i+5)=-sum1x(i)-a*sum2x(i)+a*sum3x(i)-h(i)*dVx(i,1)+0.5*Ff(i-1,1);
        u(i)=dy(i+5);%u加速度x
    end
else
    dy(6)=-sum1x(1)-a*sum2x(1)+a*sum3x(1)-h(1)*dVx(1,1)+0.2*FLxsum;%+obx;%障碍函数
%     dy(6)=obx*FLxsum;
    u(1)=dy(6);
    for i=2:n
        dy(i+5)=-sum1x(i)-a*sum2x(i)+a*sum3x(i)-h(i)*dVx(i,1)+0.2*FFxsum(i-1);%+obxf(i-1)*;
        u(i)=dy(i+5);%u加速度x
    end
end

if ((y(1)-DesX)^2+(y(11)-DesY)^2) <15
%     temp=2*y(16)^2/abs(DesX-y(11));
    temp=2*y(16)^2/abs(DesX-y(11));%+0.005*FLysum;
%     temp=2*y(16)^2/15;
    if abs(temp)>80%加速度限制
        dy(16)=sign(temp)*80;
    else
        dy(16)=temp;
    end
    if y(16)>0
        dy(16)=-temp;
        u(6)=-dy(16);
    else
        u(6)=dy(16);
    end
   for i=2:n
%         dy(i+15)=-sum1y(i)-a*sum2y(i)+a*sum3y(i)-h(i)*dVy(i,1);
        dy(i+15)=-sum1y(i)-a*sum2y(i)+a*sum3y(i)-h(i)*dVy(i,1)+0.5*Ff(i-1,2);
        u(i+5)=dy(i+15);%u加速度y
    end
else
    dy(16)=-sum1y(1)-a*sum2y(1)+a*sum3y(1)-h(1)*dVy(1,1)+0.2*FLysum;%;%obx障碍函数
%     dy(16)=obx*FLysum;
    u(6)=dy(16);
    for i=2:n
        dy(i+15)=-sum1y(i)-a*sum2y(i)+a*sum3y(i)-h(i)*dVy(i,1)+0.2*FFysum(i-1);%+;+obxf(i-1)*
        u(i+5)=dy(i+15);%u加速度y
    end
end

% dy(6)=0.5*FLxsum;
% u(1)=dy(6);
% for i=2:n
%     dy(i+5)=-sum1x(i)-a*sum2x(i)+a*sum3x(i)-h(i)*dVx(i,1);
%     u(i)=dy(i+5);%u加速度x
% end
% 
% dy(16)=0.5*FLysum;
% u(6)=dy(16);
% for i=2:n
%     dy(i+15)=-sum1y(i)-a*sum2y(i)+a*sum3y(i)-h(i)*dVy(i,1);
%     u(i+5)=dy(i+15);%u加速度y
% end

dy=dy';%一个表示的符号，防bug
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