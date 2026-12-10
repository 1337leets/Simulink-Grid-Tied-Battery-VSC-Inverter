%% params_04b_pv.m
% Step 4b: a PV array with its own boost converter joins the DC link of step 4a.
%
% Power flow:  PV -> boost (MPPT) -> DC link <- DC-DC <- battery
%                                      |
%                                   inverter (holds Vdc) -> grid
% The EMS now sets the GRID power P*. The battery covers the difference:
%   P_bat* = P* - P_pv      (bal_on = 1)
% so a cloud changes the battery power, not the grid power. With bal_on = 0
% the battery keeps P_bat* = P* and the grid takes whatever the PV adds.

% Battery, DC-DC converter, DC link and Vdc loop are shared with step 4a
run(fullfile(fileparts(mfilename('fullpath')), 'params_04a_dcdc.m'));

%% PV array: one string of 720 cells (12 modules of 60 cells), ~5 kWp
% Simscape Solar Cell block, single-diode model with the datasheet values
% Isc and Voc per cell. At 1000 W/m2 and 25 degC: Voc = 490 V,
% MPP 413 V / 12.2 A / 5.03 kW.
Ns_pv    = 720;
Voc_cell = 0.68;                            % [V]
Isc_pv   = 13;                              % [A] (string = cell current)
Voc_pv   = Ns_pv*Voc_cell;                  % [V] (490)
C_pv     = 470e-6;                          % input capacitor [F] (sized for the voltage loop, see below)
V_pv0    = Voc_pv;                          % C_pv starts at open-circuit voltage [V]

%% Boost converter (half bridge, PV on the low side, as the battery in 4a)
%   L_pv di_pv/dt = V_pv - R_pv*i_pv - d*Vdc     (d: upper switch duty)
% d = V_pv/Vdc ~ 0.55 at the MPP. Same carrier, Tc and current loop as the
% battery converter.
L_pv  = 5e-3;                               % [H]
R_pv  = 0.05;                               % [Ohm]
dI_pv = 413*(1 - 413/Vdc_ref)/(L_pv*fsw);   % ripple at the MPP, pk-pk [A] (~7.4)
I_pv_max = 1.2*Isc_pv;                      % current reference limit [A]
Kp_pv = L_pv*wc_b;                          % current PI, 300 Hz (as the battery loop)
Ki_pv = Kp_pv*wc_b/10;

% PV voltage loop: C_pv dV/dt = i_PV(V) - i_L. The PI sets i_L* from V - V*
% (V too high -> draw more current). Linearised plant: 1/(C_pv*s + G) with the
% string conductance G = -dI/dV: 0.03 S at the MPP but 0.47 S near Voc.
% Kp = C_pv*wv puts the crossover at 50 Hz (six times below the current loop)
% where G is small. Kp must not be much smaller than G either, or near Voc
% the loop gain Kp/G collapses and the start-up crawls: with C_pv = 100 uF
% (Kp = 0.03) V_pv still lagged its reference by 40 V after 0.1 s.
fc_pvv = 50;  wc_pvv = 2*pi*fc_pvv;
Kp_pvv = C_pv*wc_pvv;                       % [A/V]   (0.15)
Ki_pvv = Kp_pvv*wc_pvv/4;                   % [A/V/s] (11.6)

%% MPPT: perturb and observe with irradiance-trend removal (dP-P&O)
% Every T_mppt the reference V_pv* moves by dV_mppt. The string power is measured
% in the last two quarters of each period, after the voltage loop has settled;
% their difference is the irradiance trend, which is removed before the step
% is judged. Without it a rising irradiance drives plain P&O away from the MPP.
T_mppt  = 10e-3;                            % [s]
N_mppt  = round(T_mppt/Tc);                 % controller periods per step (50)
dV_mppt = 4;                                % [V]
V_mppt0 = 450;                              % first reference, above the MPP [V]

%% EMS
bal_on = 1;                                 % 1: battery balances the PV, 0: battery follows P*
% Loss correction: P_bat* = P* - P_pv leaves the converter losses (~0.1 kW) to
% the grid. A slow integrator on P* - P_grid adds them to the battery share.
% The Vdc loop (20 Hz) is the fast inner loop, so the integrator stays well below it.
Ki_ems = 2*pi*3;                            % [1/s] (crossover ~3 Hz)
P_corr_max = 0.5e3;                         % [W]

%% Test profile (time compressed: a real cloud edge takes seconds, not 20 ms)
e = 1e-6;
t_P = [0  0.05  0.05+e  1];
P_P = [0  0     3e3     3e3];                       % grid power 3 kW from 0.05 s
t_Q = [0  1];         Q_Q = [0  0];
t_V = [0  1];         V_V = [Vdc_ref  Vdc_ref];
t_G = [0  0.20  0.22  0.34  0.38  1];               % irradiance [W/m2]
G_G = [1000  1000  300  300  1000  1000];           % cloud: 1000 -> 300 -> 1000
Tstop = 0.50;
