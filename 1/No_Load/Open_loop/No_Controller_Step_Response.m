clear;clc;
%============No Controller============%
% the motor is unloaded

% DC motor parameter:
J=0.01; B=0.1; Kt=0.01; Ke=0.01; R=1; L=0.5;

num=Kt;
den=[L*J (R*J+L*B) (R*B+Kt*Ke)];
G=tf(num,den)
t=0:0.01:5;

step(G,t);
grid on;
title('Open-loop step Response');
xlabel('Time');
ylabel('Angular velocity (rad/s)');