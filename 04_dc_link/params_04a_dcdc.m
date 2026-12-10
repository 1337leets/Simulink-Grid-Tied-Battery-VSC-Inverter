%% params_04a_dcdc.m
% Step 4a: the battery moves behind a bidirectional DC-DC converter, and the
% inverter regulates the DC-link voltage.
%
% Project definition: 10 kW grid-tied battery energy storage system (BESS),
% 400 V / 50 Hz grid, grid-following. Up to step 3 the battery sat directly on
% the DC link, so the battery set Vdc and the EMS power went straight to the
% inverter. From step 4a on:
%   - the DC-DC converter controls the battery current (power P_bat* from the EMS),
%   - the inverter holds Vdc at Vdc_ref and exports whatever power arrives on
%     the DC link (outer voltage loop -> P* -> i_d*),
%   - the EMS still sends Q* to the inverter.
% This is the structure that later lets a PV or wind converter share the link.

% LCL filter, controller, PWM and measurements are shared with step 3b
run(fullfile(fileparts(mfilename('fullpath')), '..', '03_battery', 'params_03b_lcl.m'));

%% Battery pack: 150 LFP cells in series, 42 Ah (20 kWh, as before)
% Fewer cells than step 3 (224): the pack voltage is now 480-503 V between
% 10 and 90 % SOC, so the DC-DC converter boosts it by about 1.5 to the link.
Ns     = 150;
AH_bat = 42;
V0_bat = Ns*OCV_cell;                       % pack OCV [V] (same cell curve as step 3)
R0_bat = Ns*1.5e-3;                         % series resistance [Ohm] (0.23)
E_bat  = Ns*3.2*AH_bat;                     % nominal energy [Wh] (20.2 kWh)
T_h    = 3600;  AH_sim = AH_bat;            % short test, real time (no compression)
SOC0   = 0.5;
Vbat0  = interp1(SOC_bp, V0_bat, SOC0);     % OCV at SOC0 [V] (495)

%% DC link
% Vdc_ref must stay above what the inverter needs for the grid voltage
% (~655 V with linear SPWM, stage 2b) with margin for the LCL filter and Q.
Vdc_ref = 750;                              % [V]
Vdc     = Vdc_ref;                          % C_dc precharged to the reference [V]
C_dc    = 1e-3;                             % [F] (as in step 3)

%% Bidirectional DC-DC converter (half bridge, battery on the low side)
% Upper switch duty d: average midpoint voltage v_m = d*Vdc, battery side
%   L_b di_bat/dt = V_bat - R_b*i_bat - d*Vdc     (i_bat > 0: discharge)
% so d = V_bat/Vdc ~ 0.66 in steady state. Same carrier and controller period
% as the inverter (fsw = 5 kHz, Tc = 200 us), so the measurements and the
% loop delay are the same as in stage 2c.
L_b = 5e-3;                                 % [H]
R_b = 0.05;                                 % inductor + switch resistance [Ohm]
dI_b = Vbat0*(1 - Vbat0/Vdc_ref)/(L_b*fsw); % current ripple, pk-pk [A] (~6.7)
I_bat_max = 1.2*S_rated/(Ns*3.2);           % battery current limit [A] (25)

% Battery current loop: same design as the inverter current loop (stage 2b),
% bandwidth 300 Hz, delay 2*Tc -> about 47 deg phase margin. R_b is tiny, so
% pole-zero cancellation would put the PI zero at R_b/L_b = 10 rad/s and leave
% a very slow integrator. The zero goes a decade below crossover instead.
fc_b = 300;  wc_b = 2*pi*fc_b;
Kp_b = L_b*wc_b;                            % [V/A]   (9.4)
Ki_b = Kp_b*wc_b/10;                        % [V/A/s] (1776)
% V_bat is fed forward, so the PI only supplies the inductor voltage.

%% DC-link voltage loop (in the inverter controller)
% Controlled quantity: stored energy W = C_dc*Vdc^2/2, so that the plant is
% linear: dW/dt = P_dcdc - P_inv  ->  1/s.
% P* (inverter) = P_ff + PI(W - W_ref)   (Vdc too high -> export more)
% Kp = wv sets the crossover; the PI zero at wv/3 gives ~72 deg phase margin.
% wv is 20 Hz, 15 times below the current loop, which then looks ideal.
fc_v = 20;  wc_v = 2*pi*fc_v;
Kp_v = wc_v;                                % [1/s]   (126)
Ki_v = wc_v^2/3;                            % [1/s^2] (5264)
% Feedforward of the measured battery power (V_bat*i_bat): the loop then only
% corrects the converter losses and the transients. Without it, a 10 kW step
% would swing Vdc by roughly dP/(C_dc*Vdc*wc_v) ~ 100 V.
ff_on = 1;                                  % 1: feedforward on, 0: off (for comparison)

%% Test profile (EMS: battery power and reactive power, Vdc_ref)
e = 1e-6;
t_P = [0  0.05  0.05+e  0.22  0.22+e  1];
P_P = [0  0     8e3     8e3   -5e3    -5e3];     % discharge 8 kW, then charge 5 kW (|S| stays under 10 kVA with Q)
t_Q = [0  0.15  0.15+e  1];
Q_Q = [0  0     -4e3    -4e3];                   % absorb 4 kvar
t_V = [0  0.32  0.32+e  1];
V_V = [Vdc_ref  Vdc_ref  720  720];              % Vdc_ref step
Tstop = 0.40;
