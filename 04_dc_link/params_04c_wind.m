%% params_04c_wind.m
% Step 4c: a small wind turbine joins the DC link of step 4b.
%
% Power flow:  wind -> PMSG -> diode rectifier -> boost (MPPT) -> DC link
%              PV -> boost (MPPT) -----------------------------> DC link
%              battery <-> DC-DC ------------------------------> DC link
%                                                                   |
%                                                    inverter (holds Vdc) -> grid
% The EMS sets the grid power P*; the battery covers the difference:
%   P_bat* = P* - P_pv - P_wind   (bal_on = 1)

% Battery, PV, DC link, Vdc loop and EMS are shared with step 4b
run(fullfile(fileparts(mfilename('fullpath')), 'params_04b_pv.m'));

%% Wind turbine: 5 kW at 12 m/s, fixed pitch, direct drive
% Simscape "Wind Turbine (Mechanical)" block with its default Cp(lambda, beta)
% table: at beta = 0 the maximum is Cp = 0.50 at the tip-speed ratio lambda = 8.
%   P_turbine = rho/2 * pi*R^2 * Cp(lambda) * v^3,   lambda = w*R/v
rho_air = 1.225;                            % [kg/m^3]
R_wt    = 1.75;                             % rotor radius [m] -> 5.1 kW at 12 m/s
lam_opt = 8;                                % tip-speed ratio at Cp_max
Cp_max  = 0.5009;
v_rated = 12;                               % [m/s]
P_wt_rated = rho_air/2*pi*R_wt^2*Cp_max*v_rated^3;   % [W] (5.1 kW)
w_rated = lam_opt*v_rated/R_wt;             % [rad/s] (55, i.e. 525 rpm)
% Rotor inertia, time compressed by the same idea as the irradiance ramps of 4b:
% a real 5 kW rotor has J ~ 2 kg m^2 and takes seconds to change speed. With
% J = 0.1 kg m^2 the mechanical time constant J*w/T is about 0.06 s.
J_wt = 0.1;                                 % turbine [kg m^2]
J_g  = 0.01;                                % generator [kg m^2]
J_w  = J_wt + J_g;                           % one inertia, in the PMSG block

%% PMSG: 10 pole pairs, the rectified voltage stays below Vdc at all speeds
%   E_peak (phase) = psi*p*w,   V_rect (no load) = 3*sqrt(3)/pi * E_peak
% At rated speed V_rect ~ 445 V at no load and ~390 V at 5 kW (commutation
% drop of the stator inductance), so the boost runs at d ~ 0.5.
p_g   = 10;                                 % pole pairs (f = 87 Hz at rated speed)
psi_g = 0.49;                               % PM flux linkage [Wb]
Ls_g  = 5e-3;                               % Ld = Lq [H]
Rs_g  = 0.4;                                % stator resistance [Ohm]

%% Boost converter (third half bridge on the DC link, as the PV converter)
C_w   = 470e-6;                             % rectifier output capacitor [F]
L_w   = 5e-3;                               % [H]
R_w   = 0.05;                               % [Ohm]
I_w_max = 20;                               % current reference limit [A]
Kp_w = L_w*wc_b;                            % current PI, 300 Hz (as battery and PV)
Ki_w = Kp_w*wc_b/10;

%% MPPT
% mppt_w = 1: optimal torque. At lambda_opt the turbine power is k_opt*w^3, so
%   P_w* = k_opt*w^3,   k_opt = rho/2*pi*R^5*Cp_max/lambda_opt^3
% needs only the generator speed: no anemometer, no search. If the rotor is
% too fast, P_w* is larger than the turbine power and the rotor slows down
% (and the other way round), so it settles at lambda_opt.
% mppt_w = 2: perturb and observe (hill climbing) on the speed, for comparison.
% Every T_po the speed reference w* moves by dw_po; a speed PI sets the
% generator torque. The turbine power is measured over the last quarter of each
% period, when the speed has settled. P&O on the power command does not work
% here: below lambda_opt a fixed power command is unstable and the rotor stalls.
mppt_w = 1;
k_opt  = rho_air/2*pi*R_wt^5*Cp_max/lam_opt^3;   % [W s^3/rad^3] (0.031)
T_po   = 20e-3;                             % P&O period [s]
N_po   = round(T_po/Tc);                    % controller periods per step (100)
dw_po  = 1.5;                               % speed step [rad/s] (lambda changes by ~0.25)
fc_s   = 15;  wc_s = 2*pi*fc_s;             % speed loop: J dw/dt = T_turbine - T_g
Kp_s   = J_w*wc_s;                          % [N m s/rad] (10.4)
Ki_s   = Kp_s*wc_s/4;                       % [N m/rad]   (245)
T_g_max = 2*P_wt_rated/w_rated;             % generator torque limit [N m] (186)

%% Test profile (time compressed, like the cloud of 4b)
% PV at 1000 W/m2 all the time; the wind goes 10 -> 12 -> 8 m/s.
t_G = [0  1];   G_G = [1000  1000];
t_v = [0  0.15  0.20  0.35  0.37  1];       % wind speed [m/s]
v_v = [10  10   12    12    8     8];
v_w0  = v_v(1);
w_w0  = lam_opt*v_w0/R_wt;                  % rotor starts at the optimum [rad/s]
V_w0  = 3*sqrt(3)/pi*psi_g*p_g*w_w0;        % C_w precharged to the no-load voltage [V]
Tstop = 0.60;
