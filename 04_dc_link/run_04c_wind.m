%% run_04c_wind.m
% Step 4c: small wind turbine (PMSG + diode rectifier + boost) on the DC link of step 4b.
% Test (params_04c_wind): PV at 1000 W/m2, the EMS asks for P* = 3 kW from
% 0.05 s, the wind goes 10 -> 12 m/s (0.15-0.20 s) and 12 -> 8 m/s (0.35-0.37 s).
%   A  MPPT by optimal torque, P_w* = k_opt*w^3 (model default)
%   B  MPPT by perturb and observe on the speed reference (with a speed loop), for comparison

here = fileparts(mfilename('fullpath'));
addpath(here);
m = 'vsi_04c_wind';
load_system(fullfile(here, [m '.slx']));
params_04c_wind;

runs = {'A optimal torque', Simulink.SimulationInput(m).setVariable('mppt_w', 1)
        'B P&O',            Simulink.SimulationInput(m).setVariable('mppt_w', 2)};
cache = fullfile(tempdir, 'step04c_runs.mat');      % reuse the runs when only the plot changes
src = [dir(fullfile(here, [m '.slx'])); dir(fullfile(here, '..', '0*', 'params_*.m'))];
if isfile(cache) && dir(cache).datenum > max([src.datenum])
    load(cache, 'R');
    fprintf('runs loaded from %s\n', cache);
else
    tic
    for c = size(runs, 1):-1:1                      % one run at a time: the 1 us logs are large
        Simulink.sdi.clear;                         % the Data Inspector keeps a copy of every run in tempdir
        R(c, 1) = collect(sim(runs{c, 2}, 'ShowProgress', 'off'));
        if numel(R(c).t) < 1e3
            error('run %s logged no data (low disk space turns logging off)', runs{c, 1});
        end
    end
    Simulink.sdi.clear;
    fprintf('%d runs in %.0f s\n', size(runs, 1), toc);
    save(cache, 'R');
end
N = round(Tc/Ts);                                   % samples per carrier period

%% Turbine: Cp(lambda) at beta = 0 (default table of the Wind Turbine block)
lam_tab = [0 2 4 6 8 10 12 14 15];
Cp_tab  = [0.0010 0.0161 0.1446 0.3865 0.5009 0.4404 0.2545 0.0002 -0.1384];
A_wt = pi*R_wt^2;
Pavail = @(v) rho_air/2*A_wt*Cp_max*v.^3;           % at the optimal tip-speed ratio
vwind = @(t) interp1(t_v, v_v, t);

%% Table: power flow
w = {'10 m/s', [0.10 0.15]; '12 m/s', [0.30 0.35]; '8 m/s', [0.55 0.60]};
fprintf('\n--- Step 4c: wind %.1f kW at %d m/s, PV at 1000 W/m2, P* (EMS) = %.0f kW ---\n', P_wt_rated/1e3, v_rated, P_P(end)/1e3);
fprintf('%-18s %-7s %7s %6s %8s %8s %8s %8s %8s %8s\n', '', 'wind', 'w', 'lambda', 'Cp/Cpmax', 'P_avail', 'P_wind', 'P_pv', 'P_bat', 'P_grid');
for c = 1:numel(R)
    s = R(c);
    for k = 1:size(w, 1)
        kk = s.t >= w{k, 2}(1) & s.t < w{k, 2}(2);
        v = mean(vwind(w{k, 2})); wm = mean(s.wm(kk)); lam = wm*R_wt/v;
        fprintf('%-18s %-7s %5.1f rad/s %5.2f %7.1f %% %6.2f kW %6.2f kW %6.2f kW %6.2f kW %6.2f kW\n', runs{c, 1}, w{k, 1}, ...
            wm, lam, 100*interp1(lam_tab, Cp_tab, lam)/Cp_max, Pavail(v)/1e3, mean(s.vw(kk).*s.iw(kk))/1e3, ...
            mean(s.vp(kk).*s.ip(kk))/1e3, mean(s.vb(kk).*s.ib(kk))/1e3, mean(s.p(kk))/1e3);
    end
end
fprintf('(P_avail = turbine power at Cp_max; P_wind = electrical power into the boost, after the generator losses)\n');

%% Table: what the wind does to the grid and the DC link
fprintf('\n--- While the wind changes (0.15-0.60 s) ---\n');
for c = 1:numel(R)
    s = R(c);
    pg = movmean(s.p, 20*N);                       % over one grid period (20 ms)
    k0 = s.t >= 0.10 & s.t < 0.15; kk = s.t >= 0.15 & s.t < 0.60;
    dP = pg(kk) - mean(s.p(k0));
    [~, i] = max(abs(dP));
    fprintf('%-18s grid power moves by %+5.2f kW, Vdc within %+5.1f / %+5.1f V of %d V\n', runs{c, 1}, dP(i)/1e3, ...
        min(s.vdc(kk)) - Vdc_ref, max(s.vdc(kk)) - Vdc_ref, Vdc_ref);
end
kk = R(1).t >= 0.30 & R(1).t < 0.35; r = @(x) max(x) - min(x);
fprintf('Wind boost current ripple at 12 m/s: %.1f A pk-pk; V_w ripple %.1f V pk-pk\n', ...
    r(R(1).iw(kk) - movmean(R(1).iw(kk), N)), r(R(1).vw(kk) - movmean(R(1).vw(kk), N)));

%% Figure
fig = figure('Name', 'Step 4c - wind', 'Position', [100 40 1000 950], 'Visible', 'off');
try theme(fig, 'light'); catch, end
tl = tiledlayout(4, 1, 'TileSpacing', 'compact');
title(tl, 'Step 4c: wind turbine (PMSG, diode rectifier, boost) on the DC link');
tg = linspace(0, Tstop, 601);
col = [0 0.447 0.741; 0.850 0.325 0.098];          % case A blue, case B orange in both top plots
nexttile; hold on
plot(tg, Pavail(vwind(tg))/1e3, 'k--');
for c = 1:numel(R), plot(R(c).t, movmean(R(c).vw.*R(c).iw, N)/1e3, 'Color', col(c, :)); end
grid on; ylabel('[kW]'); legend('P at C_{p,max}', 'P_{wind}: optimal torque', 'P_{wind}: P&O', 'Location', 'southeast');
title('Wind power (wind 10 \rightarrow 12 \rightarrow 8 m/s)');
nexttile; hold on
yline(lam_opt, 'k--');
for c = 1:numel(R), plot(R(c).t, R(c).wm*R_wt./vwind(R(c).t), 'Color', col(c, :)); end
grid on; ylabel('\lambda'); ylim([4 12]); legend('\lambda_{opt}', 'optimal torque', 'P&O', 'Location', 'northeast');
title('Tip-speed ratio \lambda = \omega R / v');
for c = 1:numel(R)
    s = R(c);
    nexttile; hold on
    plot(s.t, movmean(s.vp.*s.ip, N)/1e3); plot(s.t, movmean(s.vw.*s.iw, N)/1e3);
    plot(s.t, movmean(s.vb.*s.ib, N)/1e3); plot(s.t, movmean(s.p, 20*N)/1e3);
    grid on; ylabel('[kW]'); ylim([-9 7]);
    legend('P_{pv}', 'P_{wind}', 'P_{bat}', 'P_{grid}', 'Location', 'eastoutside');
    title(['Case ' runs{c, 1}]);
end
xlabel('Time [s]');
exportgraphics(fig, fullfile(here, '..', 'images', 'step04c_results.png'), 'Resolution', 110);
close(fig)

%% ---------------- helpers ----------------
function s = collect(out)
L = out.logsout; g = @(n) L.get(n).Values;
N = 200;
s.t = g('Vdc').Time;
s.vdc = movmean(asCols(g('Vdc')), N);
s.vb = asCols(g('V_bat')); s.ib = asCols(g('I_bat'));
s.vp = asCols(g('V_pv')); s.ip = asCols(g('I_pv'));
s.vw = asCols(g('V_w')); s.iw = asCols(g('I_w')); s.wm = asCols(g('w_m'));
v = asCols(g('Vabc_pcc')); i = asCols(g('Iabc_pcc'));
s.p = sum(v.*i, 2);
end

function d = asCols(ts)
d = squeeze(ts.Data);
if size(d, 1) ~= numel(ts.Time), d = d.'; end
d = double(d);
end
