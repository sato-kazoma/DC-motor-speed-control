clear;clc;
%============No Controller============%
% the motor is loaded

% DC motor parameter:
J=0.01; B=0.1; Kt=0.01; Ke=0.01; R=1; L=0.5;
s=tf('s');
t=0:0.01:5;

Gv=Kt/(L*J*s^2 + (R*J+L*B)*s + (R*B+Kt*Ke))
Gl=-(L*s+R)/(L*J*s^2 + (R*J+L*B)*s + (R*B+Kt*Ke))

l=(zeros(size(t)));
l(t >= 2) = 0.012;
v=10.01*ones(size(t));

[yv,~]=lsim(Gv,v,t);
[yl,~]=lsim(Gl,l,t);
y=yv+yl;

figure;
plot(t,y,'LineWidth',1.1);
grid on;
title('Open-Loop Step Response - Loaded Motor');
xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');