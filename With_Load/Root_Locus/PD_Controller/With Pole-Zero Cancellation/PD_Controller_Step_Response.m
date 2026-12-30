clear;clc;
%============PD Controller============%
% The motor is initially unloaded.
% A load torque is applied at t = 2 s.

% DC motor parameter:
J=0.01; B=0.1; Kt=0.01; Ke=0.01; R=1; L=0.5;
s=tf('s');
t=0:0.01:5;

Gv=Kt/(L*J*s^2 + (R*J+L*B)*s + (R*B+Kt*Ke))
Gl=-(L*s+R)/(L*J*s^2 + (R*J+L*B)*s + (R*B+Kt*Ke))
l=(zeros(size(t)));
l(t >= 2) = 0.012;
v=ones(size(t));

% Mathemathical operations
% NOTE:
% The original transfer function is normalized
% by dividing numerator and denominator by 0.005
% Simplified DC motor transfer function:
% Gv(s) = 2/(s^2 + 12*s + 20.02)

% Poles G --> (-b +- sqrt(b^2 - 4*a*c))/ 2*a --> -9.9975 , -2.0025
% Slower pole --> 2.0025
% C_PD(s) = Kd*(s+Z) , Z = Kp/Kd
% Pole-Zero Cancellation --> -Kp/Kd = -2.0025

% L = Gv*C_PD --> L = (2*Kd*(s+Z))/(s^2 + 12*s + 20.02)
% if Kp/Kd = 2.0025 --> ...
% ... L = (2*Kd*(s+2.0025))/(s+2.0025)*(s+9.9975)
% --> L = (2*Kd)/(s+9.9975)
% Tv = (Gv*C_PD)/(1+Gv*C_PD) --> (2*Kd)/(s + 9.9975+2*Kd)
    
% ess for step input and type 0 system --> ess = 1/(1+K_pos)
% K_pos = lim (s->0) Gv*H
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
G2=C2*Gv;
Tv=feedback(C1*Gv,1);
Tl=Gl/(1+C1*Gv);
[yv,~]=lsim(Tv,v,t);
[yl,~]=lsim(Tl,l,t);
y=yv+yl;

Poles=pole(Tv);
disp('Closed-loop Poles'); disp(Poles);
Zeros=zero(Tv);
disp('Closed-loop Zeros'); disp(Zeros);

subplot(2,1,1)
rlocus(G2)
title('PD Controller Root Locus')
xlabel('Real Axis')
ylabel('Imaginary Axis')

subplot(2,1,2)
plot(t,y,'LineWidth',1.1);
title('PD Step Response With Load')
xlabel('Time (s)')
ylabel('Angular velocity (rad/s)')
legend('Kp=190.24 , Kd=95')
grid on;