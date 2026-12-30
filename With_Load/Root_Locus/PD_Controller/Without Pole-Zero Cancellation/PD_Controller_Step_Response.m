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

% C_PD = Kp+Kd*s --> C_PD = Kd*(s+(Kp/Kd))
% Gv*C_PD = (2*Kd*s + 2*Kp)/(s^2 + 12*s + 20.02) 
% or Gv*C_PD = 2*Kd*(s+Z)/(s^2 + 12*s + 20.02)
% Z = Kp/Kd
% zeros = 1 --> -Kp/Kd
% poles = 2 --> -2.0025 , -9.9975
% gain = Kd

% Mp*100 =100*e^((-pi*zeta)/sqrt(1-zeta^2))
% --> zeta=((-ln(Mp))/sqrt(pi^2+ln(Mp)^2))
% --> if Mp <0.05 --> zeta >= 0.69 --> zeta = 0.7

% ess for step input and type 0 system --> ess = 1/(1+K_pos)
% K_pos = lim (s->0) Gv*H
% --> K_pos = lim (s->0) (2*Kd*s + 2*Kp)/(s^2 + 12*s + 20.02)
% --> K_pos = 2*Kp/20.02
% --> ess = 20.02/(20.02+2*Kp)
% for ess < 0.05 --> Kp > 190.19
    
% P --> s^2 + (12+2*Kd)*s + (20.02+2*Kp)=0
% standard second-order system => s^2 + 2*zeta*wn*s + wn^2
% s^2 + 2*zeta*wn*s + wn^2 = s^2 + (12+2*Kd)*s +(20.02+2*Kp)
% wn^2 = 20.02+2*Kp --> wn = sqrt(2*KP+20.02)
% for Kp > 190.19 , wn > 20.01 --> wn = 21

% zeta = 0.7 , wn = 21
% sd = -zeta*wn +- i wn*sqrt(1-zeta^2)
% --> sd = -14.7 +- 14.997i

% sigma(theta(zeros)) - sigma(theta(poles)) = (2*K + 1)*180
% zeros = 1 --> -Kp/Kd
% poles = 2 --> -2.0025 , -9.9975
% Z = Kp/Kd
% theta(Z) - theta(p1) - theta(p2) = -180
% --> theta(Z) = theta(p1) + theta(p2) - 180
% theta(p1) = 180 - atan((14.997)/(14.7-2.0025)) =130.254
% theta(p2) = 180 - atan((14.997)/(14.7-9.9975)) =107.409
% theta(Z) = 130.254 + 107.409 - 180 = 57.663
% Z = 14.7 + (14.997)/(tan(theta(Z))) --> Z = 24.194

% Kd = |(sd+2.0025)*(sd+9.9975)| / (2*|sd+Z|)
% |(sd+2.0025)| = 19.65
% |(sd+9.9975)| = 15.716
% |(sd+24.194)| = 17.751 -->* 2 = 35.502
% Kd = 8.7 , Kp = Kd*Z --> Kp = 210.49

zeta=0.7;
wn=21;
Kp=210.49;
Kd=8.7;
Z=Kp/Kd;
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
hold on;
sgrid(zeta,wn);
plot([-14.7 -14.7],[-14.997 14.997],'r*','LineWidth',1.5)
title('PD Controller Root Locus')
xlabel('Real Axis')
ylabel('Imaginary Axis')

subplot(2,1,2)
plot(t,y,'LineWidth',1.1);
title('PD Step Response With Load')
xlabel('Time (s)')
ylabel('Angular velocity (rad/s)')
legend('Kp=210.49 , Kd=8.7')
grid on;