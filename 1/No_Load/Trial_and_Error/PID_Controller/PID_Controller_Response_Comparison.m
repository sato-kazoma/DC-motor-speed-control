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

PID_gains=[
    25 50 1
    50 50 2
    50 100 3
    50 100 4
    ];

figure;
hold on;
grid on;
for i=1:size(PID_gains,1)
    Kp=PID_gains(i,1);
    Ki=PID_gains(i,2);
    Kd=PID_gains(i,3);
    C=Kp+(Ki/s)+Kd*s;
    T=feedback(C*G,1);
    [y,t_out]=step(T,t);
    plot(t_out,y,'LineWidth',1.1);
end

title('PID Controller Step Response Comparison');
xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');
legend(...
'Kp=25, Ki=50 Kd=1',...
'Kp=50, Ki=50 Kd=2',...
'Kp=50, Ki=100 Kd=3',...
'Kp=50, Ki=100 Kd=4'...
... 
);