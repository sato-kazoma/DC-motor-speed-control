clear;clc;
%============PI Controller============%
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
% Gv = 2/(s^2 + 12*s + 20.02)

% P --> s^3 + 12*s^2 + (20.02+2*Kp)*s + 2*Ki =0
% Mp*100 =100*e^((-pi*zeta)/sqrt(1-zeta^2))
% --> zeta=((-ln(Mp))/sqrt(pi^2+ln(Mp)^2))
% --> if Mp <0.05 -> zeta >= 0.69 --> zeta =0.7
% Ts =4/(zeta*wn)
% if Ts <1.5 -> wn >= 3.81 --> wn =4

% sd = -zeta*wn +- i wn*sqrt(1-zeta^2)
% zeta =0.7 , wn =4 --> sd = -2.8 +- 2.85i
% --> sd = s^2 + 5.6*s + 16

% P = sd --> ...
% s^3 + 12*s^2 + (20.02+2*Kp)*s + 2*Ki = (s^2 + 5.6*s + 16) * (s + p)
% --> p = 6.4 --> |p| / |Re s1,2| > 5 or 10 --> 6.4/2.8 = 2.286
% Since the poles are too close, the third pole cannot be assumed to be non-dominant.

% 20.02+2*Kp = 5.6*p+16 --> Kp = 15.92
% 2*Ki = 16*p --> Ki = 51.2

zeta=0.7;
wn=4;
Kp=15.92;
Ki=51.2;
Z=Ki/Kp;
C1=Kp+(Ki/s);
C2=(s+Z)/s;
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
plot([-2.8 -2.8],[-2.85 2.85],'r*','LineWidth',1.5)
title('PI Controller Root Locus')
xlabel('Real Axis')
ylabel('Imaginary Axis')

subplot(2,1,2)
plot(t,y,'LineWidth',1.1);
title('PI Step Response With Load')
xlabel('Time (s)')
ylabel('Angular velocity (rad/s)')
legend('Kp=15.92 , Ki=51.2')
grid on;