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

PI_gains=[
    25 30
    50 30
    50 60
    40 50
    ];

figure;
hold on;
grid on;
for i=1:size(PI_gains,1)
    Kp=PI_gains(i,1);
    Ki=PI_gains(i,2);
    C=Kp+(Ki/s);
    T=feedback(C*G,1);
    [y,t_out]=step(T,t);
    plot(t_out,y,'LineWidth',1.1);
end

title('PI Controller Step Response Comparison');
xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');
legend(...
'Kp=25, Ki=30',...
'Kp=50, Ki=30',...
'Kp=50, Ki=60',...
'Kp=40, Ki=50'...
... 
);