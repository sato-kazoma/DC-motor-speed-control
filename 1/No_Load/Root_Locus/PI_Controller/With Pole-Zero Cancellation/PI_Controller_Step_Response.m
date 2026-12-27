clear;clc;
%============PI Controller============%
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
% C_Pi(s) = Kp*((s+Z)/s) , Z =Ki/Kp
% Pole-Zero Cancelation --> -Ki/Kp = -2.0025 --> Ki = 2.0025*Kp
% T = (G*C_Pi)/(1+G*C_Pi) --> ...
% ...(2*Kp*(s+Z))/(s^3 + 12*s^2 + (20.02+2*Kp)*s + 2*Ki)
    
% if Ki = 2.0025*Kp --> ...
% ...T = (2*Kp*(s+2.0025))/(s^3 + 12*s^2 + (20.02+2*Kp)*s + 4.005*Kp)

% Polynomial Factorization (s+2.0025) ...
% synthetic division --> (s + 2.0025)*(s^2 + 9.9975*s + 2*Kp)
% --> T = (2*Kp*(s+2.0025))/(s + 2.0025)*(s^2 + 9.9975*s + 2*Kp)
% --> T = (2*Kp)/(s^2 + 9.9975*s + 2*Kp)
% standard second-order system --> s^2 + 2*zeta*wn*s + wn^2
% (2*Kp)/(s^2 + 9.9975*s + 2*Kp) = s^2 + 2*zeta*wn*s + wn^2

% Mp*100 =100*e^((-pi*zeta)/sqrt(1-zeta^2))
% --> zeta=((-ln(Mp))/sqrt(pi^2+ln(Mp)^2))
% --> if Mp <0.05 -> zeta >= 0.69 --> zeta =0.7
% wn^2 = 2*Kp --> wn = sqrt(2*Kp)
% 2*Kp = (9.9975/(2*zeta))^2
% --> Kp = 25.5
% Ki = 2.0025*Kp --> Ki = 51.06
% wn = 7.141

Kp=25.5;
Ki=51.06;
Z=Ki/Kp;
C1=Kp+(Ki/s);
C2=(s+Z)/s;
G2=C2*G;
T=feedback(C1*G,1);
zeta=0.7;
wn=7.141;
Poles=pole(T);
disp('Closed-loop Poles'); disp(Poles);
Zeros=zero(T);
disp('Closed-loop Zeros');disp(Zeros);

subplot(2,1,1)
rlocus(G2)
hold on;
sgrid(zeta,wn);
plot([-4.99 -4.99],[-5.09 5.09],'r*','LineWidth',1.5)
title('PI Controller Root Locus')
xlabel('Real Axis')
ylabel('Imaginary Axis')

subplot(2,1,2)
[y,t_out]=step(T,t);
plot(t_out,y,'Linewidth',1.1)
title('PI Step Response')
xlabel('Time (s)')
ylabel('Angular velocity (rad/s)')
legend('Kp=25.5 , Ki=51.06')
grid on;