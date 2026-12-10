%% run_04a_dcdc.m
% Step 4a: battery behind a DC-DC converter, the inverter holds Vdc.
% Test (params_04a_dcdc): P_bat* = 8 kW at 0.05 s (discharge), Q* = -4 kvar at
% 0.15 s, P_bat* = -5 kW at 0.22 s (charge), Vdc_ref 750 -> 720 V at 0.32 s.
%   A  battery power feedforward on (model default)
%   B  feedforward off: the PI alone has to move the inverter power

here = fileparts(mfilename('fullpath'));
addpath(here);
m = 'vsi_04a_dcdc';
load_system(fullfile(here, [m '.slx']));
params_04a_dcdc;

runs = {'A feedforward on',  Simulink.SimulationInput(m).setVariable('ff_on', 1)
        'B feedforward off', Simulink.SimulationInput(m).setVariable('ff_on', 0)};
cache = fullfile(tempdir, 'step04a_runs.mat');      % reuse the runs when only the plot changes
src = [dir(fullfile(here, [m '.slx'])); dir(fullfile(here, '..', '0*', 'params_*.m'))];   % model + every params file it chains
if isfile(cache) && dir(cache).datenum > max([src.datenum])
    load(cache, 'R');
    fprintf('runs loaded from %s\n', cache);
else
    tic
    out = cellfun(@(in) sim(in, 'ShowProgress', 'off'), runs(:, 2), 'UniformOutput', false);
    fprintf('%d runs in %.0f s\n', numel(out), toc);
    R = cellfun(@collect, out);
    clear out
    save(cache, 'R');
end
N = round(Tc/Ts);                                   % samples per carrier period

%% Table: DC-link voltage
fprintf('\n--- Step 4a: DC-link voltage (Vdc_ref = %d V, C_dc = %.1f mF, Vdc loop %d Hz) ---\n', Vdc_ref, C_dc*1e3, fc_v);
fprintf('%-20s %18s %18s %14s\n', '', 'P_bat* 0 -> 8 kW', 'P_bat* 8 -> -5 kW', 'ref -> 720 V');
fprintf('%-20s %8s %9s %8s %9s %6s %7s\n', '', 'peak dV', 'settle', 'peak dV', 'settle', 'Vdc', 'settle');
for k = 1:numel(R)
    s = R(k);
    [d1, t1] = swing(s, 0.05, 0.15, Vdc_ref);
    [d2, t2] = swing(s, 0.22, 0.32, Vdc_ref);
    [~, t3]  = swing(s, 0.32, 0.40, 720);
    v3 = mean(s.vdc(s.t >= 0.37 & s.t < 0.40));
    fprintf('%-20s %+6.1f V %6.1f ms %+6.1f V %6.1f ms %6.1f %5.1f ms\n', runs{k, 1}, d1, t1, d2, t2, v3, t3);
end
fprintf('(Vdc averaged over one carrier period; settle = last time outside +-1 %% of the reference)\n');

%% Table: power flow
fprintf('\n--- Power flow (case A) ---\n');
s = R(1);
w = {'discharge, Q* = -4 kvar', [0.18 0.20]; 'charge',  [0.29 0.31]};
fprintf('%-26s %8s %8s %8s %9s %8s\n', '', 'P_bat', 'P_grid', 'Q', 'eff.', 'I_bat');
for k = 1:size(w, 1)
    kk = s.t >= w{k, 2}(1) & s.t < w{k, 2}(2);
    Pb = mean(s.vb(kk).*s.ib(kk))/1e3; Pg = mean(s.p(kk))/1e3; Q = mean(s.q(kk))/1e3;
    if Pb > 0, eta = Pg/Pb; else, eta = Pb/Pg; end
    fprintf('%-26s %6.2f kW %6.2f kW %+5.2f kvar %6.1f %% %6.1f A\n', w{k, 1}, Pb, Pg, Q, 100*eta, mean(s.ib(kk)));
end
kk = s.t >= 0.18 & s.t < 0.20;
r = @(x) max(x) - min(x);
fprintf('Battery current ripple at 8 kW: %.1f A pk-pk (design %.1f A), duty %.3f (V_bat/Vdc = %.3f)\n', ...
    r(s.ib(kk) - movmean(s.ib(kk), N)), dI_b, mean(s.d(s.td >= 0.18 & s.td < 0.20)), mean(s.vb(kk))/Vdc_ref);
fprintf('SOC %.2f %% -> %.2f %% over the run\n', 100*s.soc(1), 100*s.soc(end));

%% Figure
fig = figure('Name', 'Step 4a - DC-DC + Vdc control', 'Position', [100 40 1000 850], 'Visible', 'off');
try theme(fig, 'light'); catch, end
tl = tiledlayout(3, 1, 'TileSpacing', 'compact');
title(tl, 'Step 4a: battery behind a DC-DC converter, inverter holds V_{dc}');
nexttile; hold on
for k = 1:numel(R), plot(R(k).t, R(k).vdc); end
stairs(R(1).tr, R(1).vref, 'k--');
grid on; ylabel('V_{dc} [V]'); legend([runs(:, 1); {'V_{dc,ref}'}], 'Location', 'northeast');
nexttile; hold on; s = R(1);
plot(s.t, movmean(s.vb.*s.ib, N)/1e3); plot(s.t, movmean(s.p, N)/1e3); plot(s.t, movmean(s.q, N)/1e3);
grid on; ylabel('[kW], [kvar]'); legend('P_{bat}', 'P_{grid}', 'Q_{grid}', 'Location', 'northeast');
title('Case A');
nexttile; hold on
z = s.t >= 0.180 & s.t <= 0.181;
plot(s.t(z)*1e3, s.ib(z)); stairs(s.tr(s.tr >= 0.180 & s.tr <= 0.181)*1e3, s.iref(s.tr >= 0.180 & s.tr <= 0.181), 'k--');
grid on; xlabel('Time [ms]'); ylabel('i_{bat} [A]'); ylim([10 24]); legend('i_{bat}', 'i_{bat}^*', 'Location', 'north', 'Orientation', 'horizontal');
title('Battery current at 8 kW (one carrier period = 0.2 ms)');
exportgraphics(fig, fullfile(here, '..', 'images', 'step04a_results.png'), 'Resolution', 110);
close(fig)

%% ---------------- helpers ----------------
function s = collect(out)
L = out.logsout; g = @(n) L.get(n).Values;
N = 200;
s.t = g('Vdc').Time;
s.vdc = movmean(asCols(g('Vdc')), N);
s.vb = asCols(g('V_bat')); s.ib = asCols(g('I_bat')); s.soc = asCols(g('SOC'));
v = asCols(g('Vabc_pcc')); i = asCols(g('Iabc_pcc'));
s.p = sum(v.*i, 2);
s.q = ((v(:,2)-v(:,3)).*i(:,1) + (v(:,3)-v(:,1)).*i(:,2) + (v(:,1)-v(:,2)).*i(:,3))/sqrt(3);
s.tr = g('Vdc_ref').Time; s.vref = asCols(g('Vdc_ref'));
s.iref = interp1(g('i_bat_ref').Time, asCols(g('i_bat_ref')), s.tr, 'previous', 'extrap');
s.td = g('d').Time; s.d = asCols(g('d'));
end

function [dv, ts] = swing(s, t0, t1, ref)
% largest deviation from ref after t0 and the time it stays within +-1 %
k = s.t >= t0 & s.t < t1;
e = s.vdc(k) - ref; [~, i] = max(abs(e)); dv = e(i);
tt = s.t(k); out = find(abs(e) > 0.01*ref, 1, 'last');
if isempty(out), ts = 0; else, ts = (tt(out) - t0)*1e3; end
end

function d = asCols(ts)
d = squeeze(ts.Data);
if size(d, 1) ~= numel(ts.Time), d = d.'; end
d = double(d);
end
