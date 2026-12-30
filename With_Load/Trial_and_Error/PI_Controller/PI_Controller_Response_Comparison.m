clear;clc;
%============PI Controller============%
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

PI_gains=[
    25 30
    50 30
    50 60
    40 50
    ];

figure;
hold on;
grid on;
for i=1:size(PI_gains)
    Kp=PI_gains(i,1);
    Ki=PI_gains(i,2);
    C=Kp+(Ki/s);
    Tv=feedback(C*Gv,1);
    Tl=Gl/(1+C*Gv);
    [yv,~]=lsim(Tv,v,t);
    [yl,~]=lsim(Tl,l,t);
    y=yv+yl;
    plot(t,y,'LineWidth',1.1);
end
title('PI Controller Step Response');
xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');
legend(...
'Kp=25, Ki=30',...
'Kp=50, Ki=30',...
'Kp=50, Ki=60',...
'Kp=40, Ki=50'...
... 
);