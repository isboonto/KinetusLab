function R = run_all
%RUN_ALL  Every validation case; writes ../results/results.mat, the figures and the tables of the report.
here = fileparts(mfilename('fullpath')); addpath(here);
names = {'case01_step_responses', 'case02_linearisation', 'case03_frequency_response', 'case04_margins', 'case05_sampled_pid', ...
         'case06_nonlinear_motion', 'case07_lqr_cartpole', 'case08_motor_speed_loop', 'case09_pid_load', 'case10_windup', 'case11_constraints'};
if license('test', 'Symbolic_Toolbox'), fprintf('\n== derive_equations\n'); R.equations = derive_equations; end
for k = 1:numel(names)
    fprintf('\n== %s\n', names{k});
    R.(names{k}(1:6)) = feval(names{k});
end
R.matlab = version;
out = fullfile(here, '..', 'results'); if ~isfolder(out), mkdir(out); end
save(fullfile(out, 'results.mat'), 'R');
write_report_parts(R);
end
