clear;clc;
%============P Controller============%
% the motor is unloaded

% DC motor parameter:
J=0.01; B=0.1; Kt=0.01; Ke=0.01; R=1; L=0.5;

num=Kt;
den=[L*J (R*J+L*B) (R*B+Kt*Ke)];
G=tf(num,den)
t=0:0.01:5;

P_gains=[25 50 100];

figure;
hold on;
grid on;
for i=1:length(P_gains)
    Kp=P_gains(i);
    C=Kp;
    T=feedback(C*G,1);
    [y,t_out]=step(T,t);
    plot(t_out,y,'LineWidth',1.1);
end

title('P Controller Step Response Comparison');
xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');
legend('Kp=25','Kp=50','Kp=100');