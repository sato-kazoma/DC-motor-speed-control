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

dip = y_initial2 - min(y2);          % max speed drop
k = find(abs(y2-1) > 0.02, 1, 'last');
ess2 = abs(1-y_final2)*100;

fprintf('\n===== After Load Application =====\n');
fprintf('Max Speed Drop = %.4f rad/s\n', dip);
fprintf('Final Value = %.4f\n', y_final2);
fprintf('Steady-State Error = %.4f %%\n', ess2);
if isempty(k)
    fprintf('Speed stayed within 2%% band\n');
elseif k < numel(t2)
    fprintf('Recovery Time = %.3f s\n', t2(k+1));
else
    fprintf('Did not recover within 2%%\n');
end