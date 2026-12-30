clear;clc;
%============PID Controller============%
% the motor is loaded

% DC motor parameter:
J=0.01; B=0.1; Kt=0.01; Ke=0.01; R=1; L=0.5;
s=tf('s');
t=0:0.01:5;

Gv=Kt/(L*J*s^2 + (R*J+L*B)*s + (R*B+Kt*Ke))
Gl=-(L*s+R)/(L*J*s^2 + (R*J+L*B)*s + (R*B+Kt*Ke))
l=(zeros(size(t)));
l(t >= 2) = 0.012;
v=ones(size(t));

PID_gains=[
    25 50 1
    50 50 2
    50 100 3
    50 100 4
    ];

figure;
hold on;
grid on;
for i=1:size(PID_gains)
    Kp=PID_gains(i,1);
    Ki=PID_gains(i,2);
    Kd=PID_gains(i,3);
    C=Kp+(Ki/s)+Kd*s;
    Tv=feedback(C*Gv,1);
    Tl=Gl/(1+C*Gv);
    [yv,~]=lsim(Tv,v,t);
    [yl,~]=lsim(Tl,l,t);
    y=yv+yl;
    plot(t,y,'LineWidth',1.1);
end
title('PID Controller Step Response');
xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');
legend(...
'Kp=25, Ki=50, Kd=1',...
'Kp=50, Ki=50, Kd=2',...
'Kp=50, Ki=100, Kd=3',...
'Kp=50, Ki=100, Kd=4'...
... 
);