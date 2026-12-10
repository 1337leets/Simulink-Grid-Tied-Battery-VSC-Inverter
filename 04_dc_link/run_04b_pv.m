%% run_04b_pv.m
% Step 4b: PV string + boost converter (MPPT) on the DC link of step 4a.
% Test (params_04b_pv): the PV starts from open circuit, the EMS asks for
% P* = 3 kW from 0.05 s, a cloud takes the irradiance from 1000 to 300 W/m2
% (0.20-0.22 s) and back (0.34-0.38 s).
%   A  battery balances the PV: P_bat* = P* - P_pv (model default)
%   B  battery follows P* and the grid takes whatever the PV adds

here = fileparts(mfilename('fullpath'));
addpath(here);
m = 'vsi_04b_pv';
load_system(fullfile(here, [m '.slx']));
params_04b_pv;

runs = {'A battery balances', Simulink.SimulationInput(m).setVariable('bal_on', 1)
        'B battery fixed',    Simulink.SimulationInput(m).setVariable('bal_on', 0)};
cache = fullfile(tempdir, 'step04b_runs.mat');      % reuse the runs when only the plot changes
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

%% Available PV power (same single-diode model as the Solar Cell block, 25 degC)
Vt = 1.380649e-23*298.15/1.602176634e-19;
nVt = 1.5*Vt;                                       % emission coefficient ec = 1.5 (block default)
Is = Isc_pv/(exp(Voc_cell/nVt) - 1);
Pmpp = @(G) max(Ns_pv*(0:1e-4:Voc_cell).*(Isc_pv*G/1000 - Is*(exp((0:1e-4:Voc_cell)/nVt) - 1)));

%% Table: power flow
w = {'sun, 1000 W/m2', [0.17 0.20], 1000; 'cloud, 300 W/m2', [0.31 0.34], 300; 'sun again', [0.46 0.50], 1000};
fprintf('\n--- Step 4b: PV %.1f kWp, P* (EMS) = %.0f kW ---\n', Pmpp(1000)/1e3, P_P(end)/1e3);
fprintf('%-20s %-17s %8s %8s %8s %8s %7s %7s\n', '', '', 'P_mpp', 'P_pv', 'MPPT', 'P_bat', 'P_grid', 'Vdc');
for c = 1:numel(R)
    s = R(c);
    for k = 1:size(w, 1)
        kk = s.t >= w{k, 2}(1) & s.t < w{k, 2}(2);
        Pa = Pmpp(w{k, 3}); Pv = Pstring(s, kk, C_pv);
        fprintf('%-20s %-17s %6.2f kW %6.2f kW %6.1f %% %6.2f kW %6.2f kW %5.1f V\n', runs{c, 1}, w{k, 1}, Pa/1e3, Pv/1e3, ...
            100*Pv/Pa, mean(s.vb(kk).*s.ib(kk))/1e3, mean(s.p(kk))/1e3, mean(s.vdc(kk)));
    end
end
fprintf('(P_pv at the string terminals: V*i_L + C_pv*V*dV/dt; MPPT = P_pv / P_mpp; P_grid at the PCC)\n');

%% Table: what the cloud does to the grid and the DC link
fprintf('\n--- During the cloud edges (0.20-0.46 s) ---\n');
for c = 1:numel(R)
    s = R(c);
    pg = movmean(s.p, 20*N);                       % over one grid period (20 ms)
    k0 = s.t >= 0.17 & s.t < 0.20; kk = s.t >= 0.20 & s.t < 0.46;
    dP = pg(kk) - mean(s.p(k0));
    [~, i] = max(abs(dP));
    fprintf('%-20s grid power moves by %+5.2f kW, Vdc within %+5.1f / %+5.1f V of %d V\n', runs{c, 1}, dP(i)/1e3, ...
        min(s.vdc(kk)) - Vdc_ref, max(s.vdc(kk)) - Vdc_ref, Vdc_ref);
end
kk = R(1).t >= 0.17 & R(1).t < 0.20; r = @(x) max(x) - min(x);
fprintf('PV current ripple at the MPP: %.1f A pk-pk (design %.1f A); V_pv ripple %.2f V pk-pk\n', ...
    r(R(1).ip(kk) - movmean(R(1).ip(kk), N)), dI_pv, r(R(1).vp(kk) - movmean(R(1).vp(kk), N)));

%% Figure
fig = figure('Name', 'Step 4b - PV + MPPT', 'Position', [100 40 1000 950], 'Visible', 'off');
try theme(fig, 'light'); catch, end
tl = tiledlayout(4, 1, 'TileSpacing', 'compact');
title(tl, 'Step 4b: PV string with boost converter and MPPT on the DC link');
s = R(1);
tg = linspace(0, Tstop, 501); Pa = arrayfun(@(t) Pmpp(interp1(t_G, G_G, t)), tg);
nexttile; hold on
plot(tg, Pa/1e3, 'k--'); plot(s.t, movmean(s.vp.*s.ip, N)/1e3);
grid on; ylabel('[kW]'); legend('P_{mpp} available', 'P_{pv}', 'Location', 'southeast');
title('PV power (irradiance 1000 \rightarrow 300 \rightarrow 1000 W/m^2)');
nexttile; hold on
stairs(s.tv, s.vref, 'k--'); plot(s.t, movmean(s.vp, N));
grid on; ylabel('[V]'); legend('V_{pv}^* (MPPT)', 'V_{pv}', 'Location', 'northeast');
title('MPPT: perturb and observe with trend removal, 4 V every 10 ms');
for c = 1:numel(R)
    s = R(c);
    nexttile; hold on
    plot(s.t, movmean(s.vp.*s.ip, N)/1e3); plot(s.t, movmean(s.vb.*s.ib, N)/1e3); plot(s.t, movmean(s.p, 20*N)/1e3);
    grid on; ylabel('[kW]'); ylim([-6 9]);
    legend('P_{pv}', 'P_{bat}', 'P_{grid}', 'Location', 'eastoutside');
    title(['Case ' runs{c, 1}]);
end
xlabel('Time [s]');
exportgraphics(fig, fullfile(here, '..', 'images', 'step04b_results.png'), 'Resolution', 110);
close(fig)

%% ---------------- helpers ----------------
function s = collect(out)
L = out.logsout; g = @(n) L.get(n).Values;
N = 200;
s.t = g('Vdc').Time;
s.vdc = movmean(asCols(g('Vdc')), N);
s.vb = asCols(g('V_bat')); s.ib = asCols(g('I_bat'));
s.vp = asCols(g('V_pv')); s.ip = asCols(g('I_pv'));
v = asCols(g('Vabc_pcc')); i = asCols(g('Iabc_pcc'));
s.p = sum(v.*i, 2);
s.tv = g('V_pv_ref').Time; s.vref = asCols(g('V_pv_ref'));
end

function P = Pstring(s, kk, C)
% mean string power over a window: inductor power + energy released by C_pv
t = s.t(kk); v = movmean(s.vp(kk), 200);
P = mean(s.vp(kk).*s.ip(kk)) + C/2*(v(end)^2 - v(1)^2)/(t(end) - t(1));
end

function d = asCols(ts)
d = squeeze(ts.Data);
if size(d, 1) ~= numel(ts.Time), d = d.'; end
d = double(d);
end
