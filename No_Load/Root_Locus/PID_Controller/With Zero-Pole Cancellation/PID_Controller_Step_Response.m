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

% Poles G --> (-b +- sqrt(b^2 - 4*a*c))/ 2*a --> -9.9975 , -2.0025
% Slower pole --> 2.0025

% C_PID = Kp+(Ki/s)+Kd*s --> C_PID = (Kd*s^2 + Kp*s + Ki)/s
% if gain = Kd --> C_PID = Kd*((s^2 + Kp/Kd*s + Ki/Kd)/s)
% Z1 = Kp/Kd , Z2 = Ki/Kd --> C_PID = Kd*((s^2 + Z1*s + Z2)/s)
% --> C_PID = Kd*(((s+a)*(s+b))/s) = Kd*((s^2 + (a+b)*s + a*b)/s)
% a , b = Controller Zeros

% L = G*C_PID --> L = (2*Kd*(s+a)*(s+b))/(s*(s+9.9975)*(s+2.0025))
% if a = 2.0025 --> L = (2*Kd*(s+b))/(s*(s+9.9975))
% T = feedback(L,1) or L/(1+L)
% --> T = (2*Kd*s + 2*Kd*b)/(s^2 + (9.9975+2*Kd)*s + 2*Kd*b)
% standard second-order system => s^2 + 2*zeta*wn*s + wn^2
% P = s^2 + (9.9975+2*Kd)*s + 2*Kd*b

% Mp*100 =100*e^((-pi*zeta)/sqrt(1-zeta^2))
% --> zeta=((-ln(Mp))/sqrt(pi^2+ln(Mp)^2))
% --> if Mp <0.05 --> zeta >= 0.69 --> zeta = 0.7
% Ts = 4/(zeta*wn) --> wn = 4/(Ts*zeta)
% if Ts < 1.5 --> wn > 3.8 --> wn = 4

% 2*zeta*wn = 9.9975+2*Kd --> 2*Kd = 2*zeta*wn-9.9975
% --> Kd < 0 
% for Kd > 0 --> 2*zeta*wn > 9.9975 --> wn > 7.141
% --> wn = 8
% if wn = 8 , zeta = 0.7 --> Kd = 0.60125
% 2*Kd*b = wn^2 --> b = wn^2/(2*Kd) --> b = 53.22

% C_PID = Kd*((s^2 + (a+b)*s + a*b)/s) = Kd*((s^2 + Kp/Kd*s + Ki/Kd)/s)
% --> Kp/Kd = a+b , a = 2.0025 --> Kp = 33.2
% --> Ki/Kd = a*b --> Ki = 64.08

Kp=33.2;
Ki=64.08;
Kd=0.60125;
Z1=Kp/Kd;
Z2=Ki/Kd;
C1=Kp + Ki/s + Kd*s;
C2=(s^2 + Z1*s + Z2)/s;
G2=C2*G;
T=feedback(C1*G,1);
zeta=0.7;
wn=8;
Poles=pole(T);
disp('Closed-loop Poles'); disp(Poles);
Zeros=zero(T);
disp('Closed-loop Zeros');disp(Zeros);

subplot(2,1,1)
rlocus(G2)
hold on;
sgrid(zeta,wn);
plot([-5.6 -5.6],[-5.713 5.713],'r*','LineWidth',1.5)
title('PID Controller Root Locus')
xlabel('Real Axis')
ylabel('Imaginary Axis')

subplot(2,1,2)
[y,t_out]=step(T,t);
plot(t_out,y,'Linewidth',1.1)
title('PID Step Response')
xlabel('Time (s)')
ylabel('Angular velocity (rad/s)')
legend('Kp=33.2, Ki=64.08, Kd=0.60125');
grid on;