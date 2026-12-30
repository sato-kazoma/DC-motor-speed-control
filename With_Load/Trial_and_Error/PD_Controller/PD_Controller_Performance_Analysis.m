y_sim = out.simout;
t_sim = y_sim.Time;
y = y_sim.Data;

% Before Load Application

idx1 = t_sim < 2;
t1 = t_sim(idx1);
y1 = y(idx1);

info1 = stepinfo(y1,t1);

y_final1 = y1(end);
ess1 = abs(1-y_final1)*100;

fprintf('\n===== Before Load Application =====\n');
disp(info1);

fprintf('Final Value = %.4f\n',y_final1);
fprintf('Steady-State Error = %.4f %%\n',ess1);

% After Load Application

idx2 = t_sim >= 2;
t2 = t_sim(idx2)-2;
y2 = y(idx2);

y_initial2 = y2(1);
y_final2 = y2(end);

info2 = stepinfo(y2,t2,y_final2);
ess2 = abs(1-y_final2)*100;
load_deviation = abs(y_final2-y_initial2);

fprintf('\n===== After Load Application =====\n');
disp(info2);

fprintf('Final Value = %.4f\n',y_final2);
fprintf('Steady-State Error = %.4f %%\n',ess2);
fprintf('Speed Change Due to Load = %.4f rad/s\n',load_deviation);