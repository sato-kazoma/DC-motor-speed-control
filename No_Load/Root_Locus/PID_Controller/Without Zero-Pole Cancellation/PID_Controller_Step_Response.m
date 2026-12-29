clear;clc;
%============PID Controller============%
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
% G(s) = 2/(s^2 + 12*s + 20.02)

% C_PID = Kp+(Ki/s)+Kd*s --> C_PID = (Kd*s^2 + Kp*s + Ki)/s
% T = (G*C_PID)/(1+G*C_PID) , P = (1+G*C_PID)
% --> P = s^3 + (12+2*Kd)*s^2 + (20.02+2*Kp)*s + 2*Ki
% P == (s+p1)*(s+p2)*(s+p3)
% p1,p2 = -zeta*wn +- i wn*sqrt(1-zeta^2)

% Mp*100 =100*e^((-pi*zeta)/sqrt(1-zeta^2))
% --> zeta=((-ln(Mp))/sqrt(pi^2+ln(Mp)^2))
% --> if Mp <0.05 --> zeta >= 0.69 --> zeta = 0.7
% Ts = 4/(zeta*wn) --> wn = 4/(Ts*zeta)
% if Ts < 1.5 --> wn > 3.8 --> wn = 4
% --> p1,2 = -2.8 +- 2.856i
% |p3| / |Re p1,2| > 5 or 10 --> p3 > -14 --> p3 = -15

% standard second-order system => s^2 + 2*zeta*wn*s + wn^2
% --> p1,2 = s^2 + 5.6*s + 16
% (p1,2)*(s+p3) = P
% (s^2 + 5.6*s + 16)*(s+15) = s^3 + (12+2*Kd)*s^2 + (20.02+2*Kp)*s + 2*Ki
% --> 12+2*Kd = 20.6 --> Kd = 4.3
% --> 20.02+2*Kp = 100 --> Kp = 39.99
% --> 2*Ki = 240 --> Ki = 120

% if gain = Kd --> C_PID = Kd*((s^2 + Kp/Kd*s + Ki/Kd)/s)

Kp=39.99;
Ki=120;
Kd=4.3;
Z1=Kp/Kd;
Z2=Ki/Kd;
C1=Kp + Ki/s + Kd*s;
C2=(s^2 + Z1*s + Z2)/s;
G2=C2*G;
T=feedback(C1*G,1);
zeta=0.7;
wn=4;
Poles=pole(T);
disp('Closed-loop Poles'); disp(Poles);
Zeros=zero(T);
disp('Closed-loop Zeros');disp(Zeros);

% % subplot(2,1,1)
% rlocus(G2)
% hold on;
% sgrid(zeta,wn);
% plot([-2.8 -2.8],[-2.856 2.856],'r*','LineWidth',1.5)
% title('PID Controller Root Locus')
% xlabel('Real Axis')
% ylabel('Imaginary Axis')
% % 
% subplot(2,1,2)
[y,t_out]=step(T,t);
plot(t_out,y,'Linewidth',1.1)
title('PID Step Response')
xlabel('Time (s)')
ylabel('Angular velocity (rad/s)')
legend('Kp=39.99, Ki=120, Kd=4.3');
grid on;