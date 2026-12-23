function write_report_parts(R)
%WRITE_REPORT_PARTS  The figures (PDF) and tables (LaTeX) of ../report from the results of run_all.
here = fileparts(mfilename('fullpath'));
figs = fullfile(here, '..', 'report', 'figures'); tabs = fullfile(here, '..', 'report', 'tables');
if ~isfolder(figs), mkdir(figs); end
if ~isfolder(tabs), mkdir(tabs); end
grey = [0.62 0.72 0.86]; dark = [0.75 0.25 0.05]; blue = [0.10 0.30 0.65]; green = [0.10 0.50 0.25];

% ---- step responses
f = page(6.2); L = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
for s = R.case01
    ax = nexttile(L); pair(ax, s.t, s.ref, s.kl); title(ax, s.name); ylabel(ax, s.unit); xlabel(ax, 't [s]');
end
leg(L); save_as(f, 'steps');

% ---- frequency response
c = R.case03; f = page(8.5); L = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
w = logspace(0, 2, 1000); H = squeeze(freqresp(c.G, w));
ax = nexttile(L); semilogx(ax, w, 20*log10(abs(H)), '-', 'Color', grey, 'LineWidth', 2.6); hold(ax, 'on');
semilogx(ax, c.w, c.mag_kl, 'o', 'Color', dark, 'MarkerSize', 4, 'LineWidth', 1); ylabel(ax, 'Magnitude [dB]'); tidy(ax);
legend(ax, {'MATLAB (freqresp)', 'KinetusLab (stepped sine)'}, 'Location', 'southwest', 'Box', 'off');
ax = nexttile(L); ph = rad2deg(unwrap(angle(H))); semilogx(ax, w, ph, '-', 'Color', grey, 'LineWidth', 2.6); hold(ax, 'on');
semilogx(ax, c.w, c.ph_kl, 'o', 'Color', dark, 'MarkerSize', 4, 'LineWidth', 1); ylabel(ax, 'Phase [deg]'); xlabel(ax, '\omega [rad/s]'); tidy(ax);
save_as(f, 'frequency');

% ---- nonlinear motions
c = R.case06; f = page(9.5); L = tiledlayout(f, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
M = {c.pendulum, 1, 'Pendulum, 120\circ', '\theta [rad]'; c.cartpole, 2, 'Cart-pole, free', '\theta [rad]'; c.rotary, 2, 'Rotary pendulum, free', '\theta [rad]'};
for i = 1:3
    ax = nexttile(L, i); s = M{i,1}; j = M{i,2}; pair(ax, s.t, s.ref(:,j), s.kl(:,j)); title(ax, M{i,3}); ylabel(ax, M{i,4});
end
leg(L);
for i = 1:3
    ax = nexttile(L, 3 + i); s = M{i,1}; j = M{i,2};
    semilogy(ax, s.t, max(abs(s.kl_default(:,j) - s.ref(:,j)), 1e-12), '-', 'Color', blue, 'LineWidth', 1); hold(ax, 'on');
    semilogy(ax, s.t, max(abs(s.kl(:,j) - s.ref(:,j)), 1e-12), '-', 'Color', green, 'LineWidth', 1);
    ylim(ax, [1e-12 1e5]); yticks(ax, 10.^(-12:4:0)); xlabel(ax, 't [s]'); ylabel(ax, 'Error [rad]'); tidy(ax);
    if i == 1, legend(ax, {'implicitfast', 'RK4'}, 'Location', 'northwest', 'Box', 'off', 'FontSize', 7); end
end
save_as(f, 'nonlinear');

% ---- convergence
f = page(7.2); L = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
N = {c.pendulum_m, 1, 'o', 'Pendulum'; c.cartpole_m, 2, 's', 'Cart-pole'; c.rotary_m, 2, '^', 'Rotary pendulum'};
for k = 1:2
    ax = nexttile(L);
    for i = 1:3
        loglog(ax, N{i,1}.h*1e3, N{i,1}.err(k,:,N{i,2}), ['-' N{i,3}], 'LineWidth', 1.1, 'MarkerSize', 5, 'Color', pick({blue, dark, green}, i)); hold(ax, 'on');
    end
    h = N{1,1}.h; r = [1 4]; e = N{3,1}.err(k,1,2)*2.5*(h/h(1)).^r(k); loglog(ax, h*1e3, e, 'k:', 'LineWidth', 1);
    title(ax, pick({'implicitfast', 'RK4'}, k)); xlabel(ax, 'Time step h [ms]'); ylabel(ax, 'Largest error in \theta [rad]'); xticks(ax, [0.25 0.5 1 2 4]); xlim(ax, [0.2 5]); tidy(ax);
    lg = legend(ax, [N(:,4); {sprintf('slope %d', r(k))}], 'NumColumns', 2, 'Box', 'off'); lg.Location = 'northoutside';
end
save_as(f, 'convergence');

% ---- control loops
f = page(10); L = tiledlayout(f, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
a = R.case07.sweep; b = R.case08.sweep; d = R.case09.sweep; e = R.case10.sweep; g = R.case05;
P = {a.t, a.ref(:,1), a.kl_default(:,1), 'LQR cart-pole', 'x [m]'; a.t, a.ref(:,2), a.kl_default(:,2), 'LQR cart-pole', '\theta [rad]'
     g.t, g.y, g.y_kl, 'Sampled PID, |F| \leq 8 N', 'x [m]'; b.t, b.ref(:,1), b.kl_default(:,1), 'Motor speed PI', '\omega [rad/s]'
     d.t, d.ref(:,1), d.kl_default(:,1), 'PID with a load step', 'y [rad]'; e.t, e.ref(:,1), e.kl_default(:,1), 'Integrator windup', 'y'};
for i = 1:6
    ax = nexttile(L); pair(ax, P{i,1:3}); title(ax, P{i,4}); ylabel(ax, P{i,5}); if i > 3, xlabel(ax, 't [s]'); end
end
leg(L); save_as(f, 'loops');

% ---- tables
t = open_table('steps');
for s = R.case01
    fprintf(t, '%s & %s & %.2f & %.4f / %.4f & %.4f / %.4f & %.3f / %.3f \\\\\n', s.name, sci(s.err), s.pct, s.metrics');
end
fclose(t);
t = open_table('linearisation');
for s = R.case02, fprintf(t, '%s & %s & %s & %.5f & %.5f \\\\\n', s.name, sci(s.eA), sci(s.eB), s.pole + 0, round(s.pole_kl, 8) + 0); end
fclose(t);
t = open_table('margins'); m = R.case04;
q = {'Gain margin [dB]', 'at $\omega$ [rad/s]', 'Phase margin [deg]', 'at $\omega$ [rad/s]'};
for i = 1:4
    fprintf(t, '%s & %s & %s & %s & %s \\\\\n', q{i}, val(m(i,1)), val(m(i,2)), val(m(4+i,1)), val(m(4+i,2)));
end
fclose(t);
t = open_table('drawn');
row = {c.pendulum, 'Pendulum, 10 s', {'$\theta$ [rad]', '$\dot\theta$ [rad/s]'}; c.cartpole, 'Cart-pole, free, 5 s', {'$x$ [m]', '$\theta$ [rad]'}
       c.rotary, 'Rotary pendulum, free, 5 s', {'$\varphi$ [rad]', '$\theta$ [rad]'}; a, 'LQR cart-pole', {'$x$ [m]', '$\theta$ [rad]'}
       b, 'Motor speed PI', {'$\omega$ [rad/s]', '$i$ [A]'}; d, 'PID with a load step', {'$y$ [rad]', '$u$ [N\,m]'}
       e, 'Windup / anti-windup', {'$y$, windup', '$y$, anti-windup'}};
for i = 1:size(row, 1)
    s = row{i,1};
    for j = 1:2
        name = ''; if j == 1, name = row{i,2}; end
        fprintf(t, '%s & %s & %s & %s', name, row{i,3}{j}, sci(s.err(1,3,j)), pc(s.pct(1,3,j)));
        if size(s.err, 1) == 2, fprintf(t, ' & %s & %s', sci(s.err(2,3,j)), pc(s.pct(2,3,j))); else, fprintf(t, ' & -- & --'); end
        fprintf(t, ' \\\\\n');
    end
end
fclose(t);
t = open_table('sweep');
N = {'Pendulum', c.pendulum, c.pendulum_m, 1; 'Cart-pole', c.cartpole, c.cartpole_m, 2; 'Rotary pendulum', c.rotary, c.rotary_m, 2};
for i = 1:3
    v = {N{i,2}.err(1,:,N{i,4}), N{i,2}.err(2,:,N{i,4}), N{i,3}.err(2,:,N{i,4})}; lab = {'implicitfast', 'RK4', 'RK4, joint masses in the reference'};
    for k = 1:3
        nm = ''; if k == 1, nm = N{i,1}; end
        fprintf(t, '%s & %s', nm, lab{k}); fprintf(t, ' & %s', sci(v{k}(1)), sci(v{k}(2)), sci(v{k}(3)), sci(v{k}(4)), sci(v{k}(5))); fprintf(t, ' \\\\\n');
    end
end
fclose(t);
t = open_table('constraints'); k = R.case11;
v = {'Friction: position [m]', k.friction.err(:,:,1); 'Slider-crank: gap [m]', k.crank}; lab = {'implicitfast', 'RK4'};
for i = 1:2
    for j = 1:2
        nm = ''; if j == 1, nm = v{i,1}; end
        fprintf(t, '%s & %s', nm, lab{j}); for q = 1:5, fprintf(t, ' & %s', sci(v{i,2}(j,q))); end, fprintf(t, ' \\\\\n');
    end
end
fclose(t);
% single numbers used in the text
t = fopen(fullfile(tabs, 'numbers.tex'), 'w');
num = {'MatlabVersion', regexp(R.matlab, 'R\d+[ab]', 'match', 'once'); 'FreqMag', sprintf('%.3f', max(abs(R.case03.e_mag))); 'FreqPhase', sprintf('%.2f', max(abs(R.case03.e_ph)))
       'PidY', sci(g.ey); 'PidYpct', sprintf('%.2f', g.py); 'PidU', sprintf('%.2f', g.eu); 'PidUpct', sprintf('%.1f', g.pu)
       'PeriodExact', sprintf('%.8f', c.period); 'PeriodFast', sprintf('%.8f', c.period_kl(1)); 'PeriodRk', sprintf('%.8f', c.period_kl(2))
       'EnergyFast', sci(c.energy(1)); 'EnergyRk', sci(c.energy(2)); 'RefTol', sci(max([c.tolerance R.case07.tolerance])); 'WindupTol', sci(R.case10.tolerance)
       'HeldX', sci(R.case07.held(1)); 'HeldTheta', sci(R.case07.held(2)); 'GainsM', strjoin(compose('%.4f', R.case07.K), ',\\;'); 'GainsK', strjoin(compose('%.3f', R.case07.K_kl), ',\\;')};
if isfield(R, 'equations'), num(end+1,:) = {'LagrangeErr', sci(max([R.equations.error]))}; end
for i = 1:size(num, 1), fprintf(t, '\\newcommand{\\%s}{%s}\n', num{i,1}, num{i,2}); end
fclose(t);

    function f = page(h)
        f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [2 2 17 h], 'Color', 'w');
        try, theme(f, 'light'); catch, end
    end
    function pair(ax, t, ref, kl)
        plot(ax, t, ref, '-', 'Color', grey, 'LineWidth', 3); hold(ax, 'on'); plot(ax, t, kl, '--', 'Color', dark, 'LineWidth', 1); tidy(ax); xlim(ax, [t(1) t(end)]);
    end
    function v = pick(c, i), v = c{i}; end
    function tidy(ax), set(ax, 'FontSize', 8, 'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', 'XMinorGrid', 'off', 'YMinorGrid', 'off', 'TitleFontWeight', 'normal'); end
    function leg(L)
        l = legend(nexttile(L, 1), {'MATLAB', 'KinetusLab'}, 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8); l.Layout.Tile = 'south';
    end
    function save_as(f, name), exportgraphics(f, fullfile(figs, [name '.pdf']), 'ContentType', 'vector'); close(f); end
    function t = open_table(name), t = fopen(fullfile(tabs, [name '.tex']), 'w'); end
    function s = sci(x)
        if x == 0, s = '0'; return, end
        ex = floor(log10(x)); ma = round(x/10^ex, 1); if ma >= 10, ma = ma/10; ex = ex + 1; end
        s = sprintf('$%.1f\\times10^{%d}$', ma, ex);
    end
    function s = pc(x), if x < 0.001, s = '$<0.001$'; else, s = sprintf('%.3f', x); end, end
    function s = val(x), if ~isfinite(x), s = 'none'; else, s = sprintf('%.4f', x); end, end
end
