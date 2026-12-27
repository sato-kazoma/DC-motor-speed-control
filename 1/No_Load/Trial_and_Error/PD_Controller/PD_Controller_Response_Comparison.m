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

PD_gains=[
    25 2
    50 2
    50 3
    65 3
    ];

figure;
hold on;
grid on;
for i=1:size(PD_gains,1)
    Kp=PD_gains(i,1);
    Kd=PD_gains(i,2);
    C=Kp+Kd*s;
    T=feedback(C*G,1);
    [y,t_out]=step(T,t);
    plot(t_out,y,'LineWidth',1.1);
end

title('PD Controller Step Response Comparison');
xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');
legend(...
'Kp=25, Kd=2',...
'Kp=50, Kd=2',...
'Kp=50, Kd=3',...
'Kp=65, Kd=3'...
... 
);