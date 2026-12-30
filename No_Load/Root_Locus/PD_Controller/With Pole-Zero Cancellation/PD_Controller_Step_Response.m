clear;clc;
%============PD Controller============%
% the motor is unloaded

% DC motor parameter:
J=0.01; B=0.1; Kt=0.01; Ke=0.01; R=1; L=0.5;

num=Kt;
den=[L*J (R*J+L*B) (R*B+Kt*Ke)];
G=tf(num,den)
t=0:0.01:5;
s=tf('s');

% Mathemathical operations
% NOTE:
% The original transfer function is normalized
% by dividing numerator and denominator by 0.005
% Simplified DC motor transfer function:
% G = 2/(s^2 + 12*s + 20.02)

% Poles G --> (-b +- sqrt(b^2 - 4*a*c))/ 2*a --> -9.9975 , -2.0025
% Slower pole --> 2.0025
% C_PD(s) = Kd*(s+Z) , Z = Kp/Kd
% Pole-Zero Cancellation --> -Kp/Kd = -2.0025

% L = G*C_PD --> L = (2*Kd*(s+Z))/(s^2 + 12*s + 20.02)
% if Kp/Kd = 2.0025 --> ...
% ... L = (2*Kd*(s+2.0025))/(s+2.0025)*(s+9.9975)
% --> L = (2*Kd)/(s+9.9975)
% T = (G*C_PD)/(1+G*C_PD) --> (2*Kd)/(s + 9.9975+2*Kd)
    
% ess for step input and type 0 system --> ess = 1/(1+K_pos)
% K_pos = lim (s->0) G*H
% --> K_pos = lim (s->0) (2*Kd)/(s+9.9975)
% --> K_pos = (2*Kd)/9.9975
% --> ess = 9.9975/(9.9975+2*Kd)
% for ess < 0.05 --> Kd > 94.976 --> Kd = 95
% Kp = 2.0025*Kd --> Kp = 190.24

Z=2.0025;
Kd=95;
Kp=Z*Kd;
C1=Kp+(Kd*s);
C2=(s+Z);
G2=C2*G;
T=feedback(C1*G,1);

Poles=pole(T);
disp('Closed-loop Poles'); disp(Poles);
Zeros=zero(T);
disp('Closed-loop Zeros'); disp(Zeros);

subplot(2,1,1)
rlocus(G2)
title('PD Controller Root Locus')
xlabel('Real Axis')
ylabel('Imaginary Axis')

subplot(2,1,2)
[y,t_out]=step(T,t);
plot(t_out,y,'Linewidth',1.1)
title('PD Step Response')
xlabel('Time (s)')
ylabel('Angular velocity (rad/s)')
legend('Kp=190.24 , Kd=95')
grid on;