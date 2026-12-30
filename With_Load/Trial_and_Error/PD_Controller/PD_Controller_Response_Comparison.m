clear;clc;
%============PD Controller============%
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

PD_gains=[
    25 2
    50 2
    50 3
    65 3];

figure;
hold on;
grid on;
for i=1:size(PD_gains)
    Kp=PD_gains(i,1);
    Kd=PD_gains(i,2);
    C=Kp+Kd*s;
    Tv=feedback(C*Gv,1);
    Tl=Gl/(1+C*Gv);
    [yv,~]=lsim(Tv,v,t);
    [yl,~]=lsim(Tl,l,t);
    y=yv+yl;
    plot(t,y,'LineWidth',1.1);
end
title('PD Controller Step Response');
xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');
legend(...
'Kp=25, Kd=2',...
'Kp=50, Kd=2',...
'Kp=50, Kd=3',...
'Kp=65, Kd=3'...
... 
);