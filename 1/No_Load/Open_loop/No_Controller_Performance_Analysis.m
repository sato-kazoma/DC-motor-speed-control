y_sim=out.simout;
t_sim = y_sim.Time;
y = y_sim.Data;

info = stepinfo(y,t_sim)
y_final=y(end);
ess=abs(1-y_final)*100;
fprintf('Final Value = %.4f\n', y_final);
fprintf('Steady-State Error = %.4f %%\n', ess);