clear;clc;
%============P Controller============%
% the motor is unloaded

% DC motor parameter:
J=0.01; B=0.1; Kt=0.01; Ke=0.01; R=1; L=0.5;

num=Kt;
den=[L*J (R*J+L*B) (R*B+Kt*Ke)];
G=tf(num,den)
t=0:0.01:5;

% Mathemathical operations
% NOTE:
% The original transfer function is normalized
% by dividing numerator and denominator by 0.005
% Simplified DC motor transfer function:
% G(s) = 2/(s^2 + 12*s + 20.02)

% Mp*100 =100*e^((-pi*zeta)/sqrt(1-zeta^2))
% --> zeta=((-ln(Mp))/sqrt(pi^2+ln(Mp)^2))
% --> if Mp <0.05 --> zeta >= 0.69 --> zeta = 0.7
% P --> s^2 + 12*s + (20.02+2*Kp)=0
% 
% standard second-order system => s^2 + 2*zeta*wn*s + wn^2
% s^2 + 2*zeta*wn*s + wn^2 = s^2 + 12*s +(20.02+2*Kp)
% 2*zeta*wn =12 --> zeta*wn =6 --> wn=8.57
% Ts =4/(zeta*wn) --> Ts =0.667
% wn^2 =(20.02+2*Kp) --> Kp =26.7

Kp=26.7;
T=feedback(Kp*G,1);
zeta=0.7;
wn=8.57;
Poles=pole(T);
disp('Closed-loop Poles'); disp(Poles);

subplot(2,1,1)
rlocus(G)
hold on;
sgrid(zeta,wn);
plot([-6 -6],[-6.1 6.1],'r*','LineWidth',1.5)
title('P Controller Root Locus')
xlabel('Real Axis')
ylabel('Imaginary Axis')


subplot(2,1,2)
[y,t_out]=step(T,t);
plot(t_out,y,'Linewidth',1.1)
title('Step Response With Kp = 26.7')
xlabel('Time (s)')
ylabel('Angular velocity (rad/s)')
grid on;