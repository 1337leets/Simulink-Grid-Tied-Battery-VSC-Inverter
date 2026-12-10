function build_04c_wind()
%BUILD_04C_WIND Step 4c: small wind turbine (PMSG + diode rectifier + boost) on the step 4b DC link.
% Starts from the step 4b model (Save As) and changes only what step 4c needs:
%   - "DC link: battery + PV" -> "DC link: battery + PV + wind": a third branch with
%     wind turbine, PMSG, diode rectifier, C_w and a boost half bridge on the same rails;
%     outputs V_w, I_w and the rotor speed w_m
%   - "Wind control": period-average measurements, MPPT (optimal torque, or P&O
%     for comparison), boost current loop, carrier PWM
%   - "DC-DC control": P_bat* = P* - P_pv - P_wind
%   - "Vdc control": the feedforward adds the wind power
% Inverter, LCL filter, PLL, current controller and PV converter stay as in step 4b.

here = fileparts(mfilename('fullpath'));
m = 'vsi_04c_wind'; src = 'vsi_04b_pv';
nl = newline;

f4 = fullfile(here, [src '.slx']);
if ~isfile(f4), build_04b_pv; end
for s = {m, src}, if bdIsLoaded(s{1}), close_system(s{1}, 0); end, end
f = fullfile(here, [m '.slx']);
if isfile(f), delete(f); end
load_system(f4);
save_system(src, f);                         % Save As: the loaded model is now vsi_04c_wind
cb = sprintf('run(fullfile(fileparts(get_param(''%s'',''FileName'')), ''params_04c_wind.m''));', m);
set_param(m, 'PostLoadFcn', cb, 'InitFcn', cb, 'StopTime', 'Tstop');
run(fullfile(here, 'params_04c_wind.m'));
cellfun(@load_system, {'ee_lib', 'fl_lib', 'nesl_utility'});

LIB.hb   = ['ee_lib/Semiconductors &' nl 'Converters/Half-Bridge' nl '(Ideal, Switching)'];
LIB.rect = ['ee_lib/Semiconductors &' nl 'Converters/Converters/Rectifier' nl '(Three-Phase)'];
LIB.pmsm = 'ee_lib/Electromechanical/Permanent Magnet/PMSM';
LIB.wt   = ['ee_lib/Electromechanical/Wind Turbine' nl '(Mechanical)'];
LIB.mref = 'fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference';
LIB.wsen = 'fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor';
LIB.L    = 'fl_lib/Electrical/Electrical Elements/Inductor';
LIB.C    = 'fl_lib/Electrical/Electrical Elements/Capacitor';
LIB.vs   = 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor';
LIB.cs   = 'fl_lib/Electrical/Electrical Sensors/Current Sensor';
LIB.ps2s = ['nesl_utility/PS-Simulink' nl 'Converter'];
LIB.s2ps = ['nesl_utility/Simulink-PS' nl 'Converter'];
LIB.pid  = 'simulink/Discrete/Discrete PID Controller';
LIB.mf   = 'simulink/User-Defined Functions/MATLAB Function';
blk = @(name) [m '/' name];

%% ---------------- free the top-left area ----------------
dcs = blk('DC link: battery + PV');
dc  = blk('DC-DC control');
pvc = blk('PV control');
h = [];
for b = {dcs, dc, blk('PWM')}
    lh = get_param(b{1}, 'LineHandles');
    h = [h, lh.Inport, lh.Outport, lh.LConn, lh.RConn]; %#ok<AGROW>
end
delete_line(unique(h(h > 0)));
delete_block([cellfun(@(t) blk(['Goto ' t]), {'Vdc', 'SOC', 'Vbat', 'Ibat', 'Vpv', 'Ipv', 'dc_meas'}, 'UniformOutput', false), ...
    cellfun(@(t) blk(['From ' t ' (DC-DC)']), {'Vdc', 'Vbat', 'Ibat', 'PQ_ems', 'pv_meas', 'PQ_meas'}, 'UniformOutput', false), ...
    {blk('From Vdc (PWM)')}]);

%% ---------------- DC link: battery + PV + wind ----------------
set_param(dcs, 'Name', 'DC link: battery + PV + wind');
dcs = blk('DC link: battery + PV + wind');
addWind(dcs, LIB);
pr = get_param(blk('Two-Level IGBT Bridge'), 'PortHandles');
pos = get_param(dcs, 'Position');
set_param(dcs, 'Position', [pos(1) 0 pos(3) 470]);            % 9 outputs + 2 rails on the right
alignPort(dcs, 'RConn', 1, get_param(pr.RConn(1), 'Position'));
pb = get_param(dcs, 'PortHandles');
add_line(m, pb.RConn(1), pr.RConn(1), 'autorouting', 'smart');
add_line(m, pb.RConn(2), pr.RConn(2), 'autorouting', 'smart');
tags = {'Vdc', 'SOC', 'Vbat', 'Ibat', 'Vpv', 'Ipv', 'Vw', 'Iw', 'wm'};
logn = {'Vdc', 'SOC', 'V_bat', 'I_bat', 'V_pv', 'I_pv', 'V_w', 'I_w', 'w_m'};
for k = 1:numel(tags)
    o = portPos(dcs, 'Outport', k);
    add_block('simulink/Signal Routing/Goto', blk(['Goto ' tags{k}]), 'GotoTag', tags{k}, 'ShowName', 'off', ...
        'Position', [o(1)+15 o(2)-8 o(1)+55 o(2)+8]);
    gp = get_param(blk(['Goto ' tags{k}]), 'PortHandles');
    l = add_line(m, pb.Outport(k), gp.Inport(1));
    logAs(l, logn{k});
end

%% ---------------- DC-DC control: wind share ----------------
modDCDC(dc, LIB);
pos = get_param(dc, 'Position');
set_param(dc, 'Position', [pos(1) pos(4)-195 pos(3) pos(4)]);   % one more input, grows upwards
connectIn(m, dc, {'Vdc', 'Vbat', 'Ibat', 'PQ_ems', 'pv_meas', 'PQ_meas', 'w_meas'}, ' (DC-DC)');
connectGoto(m, dc, 2, 'dc_meas', [15 25]);
pd = get_param(dc, 'PortHandles'); add_line(m, pd.Outport(1), pb.Inport(2), 'autorouting', 'smart');
pp = get_param(pvc, 'PortHandles'); add_line(m, pp.Outport(1), pb.Inport(3), 'autorouting', 'smart');

%% ---------------- Wind control (above the DC-DC control) ----------------
wc = blk('Wind control');
pos = get_param(dc, 'Position');
add_block('simulink/Ports & Subsystems/Subsystem', wc, 'Position', [pos(1) pos(2)-170 pos(3) pos(2)-40], ...
    'NamePlacement', 'alternate');
buildWindCtrl(wc, m, LIB);
connectIn(m, wc, {'Vdc', 'Vw', 'Iw', 'wm'}, ' (wind)');
connectGoto(m, wc, 2, 'w_meas', [15 15]);
pw = get_param(wc, 'PortHandles'); add_line(m, pw.Outport(1), pb.Inport(1), 'autorouting', 'smart');

%% ---------------- inverter PWM above the DC link, vabc_ref around the left ----------------
pwm = blk('PWM'); pwp = get_param(pwm, 'Position');
dpos = get_param(wc, 'Position');
set_param(pwm, 'Position', [pwp(1) dpos(2)-150 pwp(3) dpos(2)-150+(pwp(4)-pwp(2))]);
p2 = portPos(pwm, 'Inport', 2);
add_block('simulink/Signal Routing/From', blk('From Vdc (PWM)'), 'GotoTag', 'Vdc', 'ShowName', 'off', ...
    'Position', [p2(1)-70 p2(2)-10 p2(1)-25 p2(2)+10]);
fp = get_param(blk('From Vdc (PWM)'), 'PortHandles'); pwh = get_param(pwm, 'PortHandles');
add_line(m, fp.Outport(1), pwh.Inport(2));
gi = get_param(blk('Gate Interface'), 'PortHandles');
add_line(m, pwh.Outport(1), gi.Inport(1), 'autorouting', 'smart');
ctrl = blk('Controller');
ch = get_param(ctrl, 'PortHandles');
co = get_param(ch.Outport(1), 'Position'); p1 = portPos(pwm, 'Inport', 1);
fr = find_system(m, 'SearchDepth', 1, 'BlockType', 'From');
xl = min(cellfun(@(x) getfield(get_param(x, 'Position'), {1}), fr)) - 30; %#ok<GFLD>
yt = p1(2) - 50;
l = add_line(m, ch.Outport(1), pwh.Inport(1));
set_param(l, 'Points', [co; xl co(2); xl yt; p1(1)-20 yt; p1(1)-20 p1(2); p1]);

%% ---------------- Controller: wind power in the Vdc feedforward ----------------
modVdc([ctrl '/Vdc control']);
set_param([ctrl '/dc_meas'], 'PortDimensions', '7');
set_param([ctrl '/Vdc control/dc_meas'], 'PortDimensions', '7');
set_param([dc '/pv_meas'], 'PortDimensions', '2');
set_param([dc '/w_meas'], 'PortDimensions', '2');
set_param([dc '/P, Q grid'], 'PortDimensions', '2');
setSize([dc '/Battery share'], 'P_bat', '1');
setSize([wc '/Wind MPPT'], 'i_ref', '1');
setSize([wc '/Duty'], 'd', '1');
for t = {'pv_meas', 'PQ_meas', 'w_meas'}
    set_param(blk(['From ' t{1} ' (DC-DC)']), 'GotoTag', t{1});   % refresh: their Gotos were created after them
end

%% ---------------- Notes ----------------
for h = find_system(m, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation')'
    delete(get_param(h, 'Object'));
end
pwp = get_param(pwm, 'Position'); fr1 = get_param(blk('From Vdc (wind)'), 'Position');
gr = get_param(blk('Ground'), 'Position'); gn = portPos(blk('Programmable Grid'), 'LConn', 1);
xr = getfield(portPos(blk('PCC V-I'), 'RConn', 1), {1}); %#ok<GFLD>
y3 = getfield(portPos(ctrl, 'Inport', 3), {2}); %#ok<GFLD>
note(m, [fr1(1) pwp(2)-130], sprintf(['Step 4c - Small wind turbine (5 kW, PMSG + diode rectifier + boost) on the DC link of step 4b\n' ...
    'DC link: battery (DC-DC), PV string (boost) and wind (PMSG, rectifier, boost) on the same 750 V link.\n' ...
    'Wind control: MPPT (optimal torque P* = k_opt*w^3, or P&O for comparison) -> boost current loop -> PWM.\n' ...
    'DC-DC control: P_bat* = P* - P_pv - P_wind (+ loss correction), so the battery covers PV and wind.\n' ...
    'Controller: Vdc control as in 4a, the feedforward is now battery + PV + wind power.']));
note(m, [gr(3)+130 gn(2)+25], sprintf('Every Simscape network needs\none Solver Configuration (f(x)=0)'));
note(m, [xr+110 y3-35], sprintf(['EMS -> SOC limits -> Q comp.: P* is the grid power\n' ...
    '(the DC-DC subtracts PV and wind), Q* goes to the inverter.']));

set_param(m, 'ZoomFactor', 'FitSystem');
save_system(m, f);
fprintf('Saved %s\n', f);
end

%% ======================= DC link: wind branch =======================
function addWind(s, LIB)
% Third converter on the same rails, right of the PV branch:
% gates wind -> half bridge; midpoint -> L_w -> I_w sensor -> rectifier (+),
% C_w and V_w sensor across the rectifier; rectifier ~ -> PMSG ~; PMSG shaft ->
% wind turbine. The rails (+ at y = 110, - at y = 360) and the two ports move right.
b = @(n) [s '/' n];
P = @(blk, side, k) portPos(b(blk), side, k);
yp = 110; yn = 360; dx = 2000;
set_param(b('+'), 'Position', [2700 103 2730 117]);   % rails end at the rectifier: generator and
set_param(b('-'), 'Position', [2700 353 2730 367]);   % turbine sit right of them, clear of the rails

add_block('simulink/Sources/In1', b('gates wind'), 'Port', '1', 'Position', [20+dx 183 50+dx 197]);  % first input
add_block(LIB.s2ps, b('gates wind S-PS'), 'Position', [90+dx 180 120+dx 200], 'FilteringAndDerivatives', 'zero');
add_block(LIB.hb, b('Wind half bridge'), 'Position', [170+dx 170 238+dx 238], ...
    'device_type', 'ee.enum.converters.switches.igbt', 'igbt_Vth', '0.5', ...
    'igbt_Ron', 'Ron_sw', 'igbt_Vf', 'Vf_sw', 'diode_param', 'ee.enum.include.yes', ...
    'diode_ModelType', 'ee.enum.converters.diodeModelType.pwl', 'diode_Ron', 'Ron_sw', 'diode_Vf', 'Vf_sw');
add_block(LIB.L, b('L_w'), 'Position', [290+dx 190 330+dx 220], 'l', 'L_w', 'r', 'R_w', 'i_L_specify', 'on', 'i_L', '0');
add_block(LIB.cs, b('I_w sensor'), 'Position', [370+dx 185 410+dx 225], 'Orientation', 'left');
add_block(LIB.C, b('C_w'), 'Orientation', 'down', 'Position', [460+dx 262 490+dx 302], ...
    'c', 'C_w', 'vc_specify', 'on', 'vc', 'V_w0');
add_block(LIB.vs, b('V_w sensor'), 'Position', [530+dx 260 570+dx 320]);
% rectifier mirrored: DC side (+, -) on the left, AC side on the right
add_block(LIB.rect, b('Diode rectifier'), 'BlockMirror', 'on', 'Position', [660+dx 250 740+dx 330]);
add_block(LIB.pmsm, b('PMSG'), 'Position', [820+dx 250 900+dx 330], ...
    'nPolePairs', 'p_g', 'pm_flux_linkage', 'psi_g', 'Ld', 'Ls_g', 'Lq', 'Ls_g', 'L0', 'Ls_g', 'Rs', 'Rs_g', 'J', 'J_w', ...
    'angular_velocity_specify', 'on', 'angular_velocity_priority', 'High', 'angular_velocity', 'w_w0*30/pi', ...
    'zero_sequence', 'ee.enum.park.zerosequence.exclude');   % star point floating: no zero-sequence current
                                                             % (with it included the partitioning solver fails at t = 0)
% turbine mirrored: shaft on the left, wind speed and pitch inputs on the right
add_block(LIB.wt, b('Wind turbine'), 'BlockMirror', 'on', 'Position', [1010+dx 240 1090+dx 320], ...
    'R_rotor', 'R_wt', 'rho_air', 'rho_air', 'includeInertia', 'false');
% one inertia on the shaft (turbine + generator, in the PMSG): two rigidly coupled
% inertias give dependent speed states and the start-up solve drops the capacitor voltages
add_block(LIB.mref, b('Stator reference'), 'Position', [900+dx 360 930+dx 390]);
add_block(LIB.wsen, b('Speed sensor'), 'Position', [950+dx 150 990+dx 190]);           % above the shaft
add_block(LIB.mref, b('Sensor reference'), 'Orientation', 'up', 'Position', [1005+dx 105 1035+dx 135]);
add_block('simulink/Sources/From Workspace', b('Wind speed profile'), 'VariableName', '[t_v.'' v_v.'']', ...
    'SampleTime', 'Ts', 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
    'BlockMirror', 'on', 'Position', [1190+dx 245 1260+dx 275]);   % mirrored: output faces v S-PS
add_block(LIB.s2ps, b('v S-PS'), 'BlockMirror', 'on', 'Position', [1130+dx 250 1160+dx 270]);
add_block('simulink/Sources/Constant', b('pitch 0'), 'Value', '0', 'BlockMirror', 'on', 'Position', [1210+dx 305 1240+dx 325]);   % below the profile label
add_block(LIB.s2ps, b('beta S-PS'), 'BlockMirror', 'on', 'Position', [1130+dx 305 1160+dx 325]);
add_block(LIB.ps2s, b('Iw PS-S'), 'Position', [440+dx 30 470+dx 50]);
add_block(LIB.ps2s, b('Vw PS-S'), 'Position', [600+dx 470 630+dx 490]);
add_block(LIB.ps2s, b('w PS-S'), 'Position', [1060+dx 160 1090+dx 180]);
add_block('simulink/Sinks/Out1', b('V_w'), 'Port', '7', 'Position', [3360 473 3390 487]);
add_block('simulink/Sinks/Out1', b('I_w'), 'Port', '8', 'Position', [3360 33 3390 47]);
add_block('simulink/Sinks/Out1', b('w_m'), 'Port', '9', 'Position', [3360 163 3390 177]);

ym = getfield(P('Wind half bridge', 'RConn', 1), {2}); %#ok<GFLD>
alignPort(b('gates wind S-PS'), 'RConn', 1, P('Wind half bridge', 'LConn', 1));
alignPort(b('gates wind'), 'Outport', 1, P('gates wind S-PS', 'Inport', 1));
alignPort(b('L_w'), 'LConn', 1, [0 ym]);
alignPort(b('I_w sensor'), 'RConn', 2, [0 ym]);
add_line(s, 'gates wind/1', 'gates wind S-PS/1');
add_line(s, [P('gates wind S-PS', 'RConn', 1); P('Wind half bridge', 'LConn', 1)]);
add_line(s, [P('Wind half bridge', 'RConn', 1); P('L_w', 'LConn', 1)]);
add_line(s, [P('L_w', 'RConn', 1); P('I_w sensor', 'RConn', 2)]);
% wind rail: I_w sensor -> rectifier +, with branches to C_w and the V_w sensor
H = @(n) get_param(b(n), 'PortHandles');
hr = H('Diode rectifier'); io = P('I_w sensor', 'LConn', 1);
rp = get_param(hr.RConn(1), 'Position'); rm = get_param(hr.RConn(2), 'Position');
xr = rp(1) - 30;
add_line(s, [io; xr io(2); xr rp(2); rp]);
for x = {P('C_w', 'LConn', 1), P('V_w sensor', 'LConn', 1)}
    add_line(s, [x{1}(1) io(2); x{1}]);
end
hp = P('Wind half bridge', 'LConn', 3); add_line(s, [hp(1) yp; hp]);   % half bridge + to the + rail
hm = P('Wind half bridge', 'RConn', 2); add_line(s, [hm; hm(1) yn]);
for x = {P('C_w', 'RConn', 1), P('V_w sensor', 'RConn', 2)}
    add_line(s, [x{1}; x{1}(1) yn]);
end
add_line(s, [rm; rm(1)-15 rm(2); rm(1)-15 yn]);                      % rectifier - to the - rail
% generator and turbine
hg = H('PMSG'); ht = H('Wind turbine'); hs = H('Speed sensor');
add_line(s, hr.LConn(1), hg.LConn(1), 'autorouting', 'smart');      % rectifier ~ -> PMSG ~
sh = get_param(hg.RConn(1), 'Position'); tr = get_param(ht.RConn(1), 'Position');
add_line(s, [sh; sh(1)+30 sh(2); sh(1)+30 tr(2); tr]);              % shaft
gc = get_param(hg.RConn(2), 'Position'); fr = getfield(H('Stator reference'), 'LConn'); %#ok<GFLD>
fp = get_param(fr, 'Position');
add_line(s, [gc; fp(1) gc(2); fp]);                                  % stator case to the reference below
sr = get_param(hs.LConn(1), 'Position');
add_line(s, [sh(1)+30 sh(2); sh(1)+30 sr(2); sr]);                  % speed sensor: branch up from the shaft
sc = get_param(hs.RConn(1), 'Position'); rr = get_param(getfield(H('Sensor reference'), 'LConn'), 'Position'); %#ok<GFLD>
add_line(s, [sc; rr(1) sc(2); rr]);
add_line(s, hs.RConn(2), getfield(H('w PS-S'), 'LConn'), 'autorouting', 'smart'); %#ok<GFLD>
add_line(s, 'Wind speed profile/1', 'v S-PS/1', 'autorouting', 'smart');
add_line(s, 'pitch 0/1', 'beta S-PS/1', 'autorouting', 'smart');
add_line(s, getfield(H('v S-PS'), 'RConn'), ht.LConn(1), 'autorouting', 'smart'); %#ok<GFLD>
add_line(s, getfield(H('beta S-PS'), 'RConn'), ht.LConn(2), 'autorouting', 'smart'); %#ok<GFLD>
% half bridge name beside the block (as for battery and PV)
hb = get_param(b('Wind half bridge'), 'Position'); set_param(b('Wind half bridge'), 'ShowName', 'off');
a = Simulink.Annotation(s, 'Wind half bridge'); a.Position = [hb(3)+6 hb(4)-2 hb(3)+16 hb(4)+8]; a.HorizontalAlignment = 'left';
% signals
ps = H('I_w sensor'); pp = H('Iw PS-S');
add_line(s, ps.RConn(1), pp.LConn(1), 'autorouting', 'smart');
add_line(s, 'Iw PS-S/1', 'I_w/1', 'autorouting', 'smart');
vv = P('V_w sensor', 'RConn', 1); vp = P('Vw PS-S', 'LConn', 1);
add_line(s, [vv; vv(1) vp(2); vp]);
add_line(s, 'Vw PS-S/1', 'V_w/1', 'autorouting', 'smart');
add_line(s, 'w PS-S/1', 'w_m/1', 'autorouting', 'smart');

set_param(s, 'MaskDisplay', sprintf(['port_label(''input'',1,''gates wind'');port_label(''input'',2,''gates bat'');port_label(''input'',3,''gates PV'');' ...
    'port_label(''output'',1,''Vdc'');port_label(''output'',2,''SOC'');port_label(''output'',3,''V_bat'');' ...
    'port_label(''output'',4,''I_bat'');port_label(''output'',5,''V_pv'');port_label(''output'',6,''I_pv'');' ...
    'port_label(''output'',7,''V_w'');port_label(''output'',8,''I_w'');port_label(''output'',9,''w_m'');' ...
    'port_label(''rconn'',1,''+'');port_label(''rconn'',2,''-'');']));
end

%% ======================= Wind control =======================
function buildWindCtrl(s, m, LIB)
% [Vdc, V_w, I_w, w_m] -> period average -> ADC (Tc) -> local tags vdc / vw / iw / wm
% MPPT (i_w*) -> boost current loop -> duty -> compute delay -> carrier PWM -> gates [upper; lower]
delete_line(s, 'In1/1', 'Out1/1');
b = @(n) [s '/' n];
y0 = 118;
set_param(b('In1'), 'Name', 'Vdc', 'Position', [20 43 50 57]);
add_block('simulink/Sources/In1', b('V_w'), 'Port', '2', 'Position', [20 83 50 97]);
add_block('simulink/Sources/In1', b('I_w'), 'Port', '3', 'Position', [20 123 50 137]);
add_block('simulink/Sources/In1', b('w_m'), 'Port', '4', 'Position', [20 163 50 177]);
set_param(b('Out1'), 'Name', 'gates', 'Position', [1690 y0+16 1720 y0+30]);
add_block('simulink/Sinks/Out1', b('w_meas'), 'Port', '2', 'Position', [1690 293 1720 307]);

add_block('simulink/Signal Routing/Mux', b('Mux meas'), 'Inputs', '4', 'Position', [90 35 95 185]);
add_block('simulink/Discrete/Discrete FIR Filter', b('Period avg'), 'Coefficients', 'b_avg', ...
    'SampleTime', 'Ts', 'Position', [130 95 190 125]);
add_block('simulink/Signal Attributes/Rate Transition', b('ADC'), 'OutPortSampleTime', 'Tc', ...
    'Position', [220 95 260 125]);
add_block('simulink/Signal Routing/Demux', b('Vdc, V_w, I_w, w_m'), 'Outputs', '4', 'Position', [300 35 305 185]);
tags = {'vdc', 'vw', 'iw', 'wm'};
for k = 1:4
    p = portPos(b('Vdc, V_w, I_w, w_m'), 'Outport', k);
    add_block('simulink/Signal Routing/Goto', b(['Goto ' tags{k}]), 'GotoTag', tags{k}, 'ShowName', 'off', ...
        'TagVisibility', 'local', 'Position', [p(1)+30 p(2)-9 p(1)+75 p(2)+9]);
end

add_block(LIB.mf, b('Wind MPPT'), 'Position', [470 y0-45 590 y0+45]);
setScript(b('Wind MPPT'), strjoin({
    'function i_ref = fcn(w, V_w, I_w, mppt_w, k_opt, I_w_max, N_po, dw_po, Kp_s, Ki_s, T_g_max, J_w, Tc)'
    '% mppt_w = 1, optimal torque: at the optimal tip-speed ratio the turbine'
    '%   power is k_opt*w^3, so P_w* = k_opt*w^3. A rotor that is too fast is'
    '%   braked harder than the wind drives it, and the other way round: the'
    '%   speed settles where lambda = lambda_opt. Only w is measured.'
    '% mppt_w = 2, perturb and observe (hill climbing) on the SPEED: every N_po'
    '%   periods w* moves by dw_po; a speed PI sets the generator torque. The'
    '%   turbine power is averaged over the last quarter of each period (speed'
    '%   settled), plus the energy still going into the rotor, J*w*dw/dt. If it'
    '%   fell, the direction turns. (P&O on the power command instead stalls the'
    '%   turbine: below lambda_opt a fixed power command is unstable.)'
    '% i_w* = P_w*/V_w for the boost current loop.'
    'persistent wr dir k acc E0 Pold xi n0'
    'if isempty(wr), wr = 0; dir = 1; k = 0; acc = 0; E0 = 0; Pold = 0; xi = 0; n0 = 0; end'
    'n = floor(N_po/4);'
    'if n0 < 3                    % first samples: the averaged speed is not valid yet;'
    '    n0 = n0 + 1;             % start at the optimal-torque point, as case A'
    '    wr = w;  xi = k_opt*max(w, 0)^2;  k = 0;  acc = 0;'
    'end'
    'if mppt_w == 1'
    '    P = k_opt*max(w, 0)^3;'
    'else'
    '    k = k + 1;'
    '    if k == N_po - n, acc = 0; E0 = J_w/2*w^2; end'
    '    if k > N_po - n, acc = acc + V_w*I_w; end'
    '    if k >= N_po'
    '        Pt = acc/n + (J_w/2*w^2 - E0)/(n*Tc);'
    '        if Pt < Pold, dir = -dir; end'
    '        Pold = Pt;  wr = max(wr + dir*dw_po, 1);  k = 0;'
    '    end'
    '    e = w - wr;                                  % too fast -> more braking torque'
    '    T = min(max(Kp_s*e + xi, 0), T_g_max);'
    '    xi = min(max(xi + Ki_s*Tc*e, 0), T_g_max);'
    '    P = T*max(w, 0);'
    'end'
    'i_ref = min(max(P/max(V_w, 50), 0), I_w_max);'}, newline), {'mppt_w', 'k_opt', 'I_w_max', 'N_po', 'dw_po', 'Kp_s', 'Ki_s', 'T_g_max', 'J_w', 'Tc'});
add_block('simulink/Sources/Step', b('run'), 'Time', 't_en', 'SampleTime', 'Tc', 'Position', [600 y0+60 630 y0+90]);
add_block('simulink/Math Operations/Product', b('hold until t_en'), 'NamePlacement', 'alternate', 'Position', [650 y0-12 680 y0+38]);
add_block('simulink/Math Operations/Sum', b('error i'), 'Inputs', '+-', 'IconShape', 'rectangular', ...
    'Position', [760 y0-12 780 y0+38]);
add_block(LIB.pid, b('PI i_w'), 'Position', [820 y0-17 900 y0+43], ...
    'Controller', 'PI', 'P', 'Kp_w', 'I', 'Ki_w', 'SampleTime', 'Tc', 'IntegratorMethod', 'Forward Euler', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'Vdc_ref/2', 'LowerSaturationLimit', '-Vdc_ref/2', ...
    'AntiWindupMode', 'clamping');
add_block(LIB.mf, b('Duty'), 'Position', [980 y0-11 1080 y0+79]);
setScript(b('Duty'), strjoin({
    'function d = fcn(v_L, V_w, Vdc)'
    '% L_w di_w/dt = V_w - d*Vdc: the PI gives the inductor voltage v_L,'
    '% V_w is fed forward and the division by Vdc removes the DC-link voltage.'
    'd = (V_w - v_L)/max(Vdc, 1);'
    'd = min(max(d, 0), 1);'}, newline), {});
add_block('simulink/Discrete/Unit Delay', b('Compute delay'), 'SampleTime', 'Tc', ...
    'InitialCondition', 'V_w0/Vdc_ref', 'Position', [1110 y0+19 1150 y0+49]);
add_block('simulink/Signal Attributes/Rate Transition', b('DAC'), 'OutPortSampleTime', 'Ts', ...
    'Deterministic', 'off', 'Position', [1180 y0+19 1220 y0+49]);
add_block('simulink/Math Operations/Gain', b('x2'), 'Gain', '2', 'Position', [1250 y0+19 1280 y0+49]);
add_block('simulink/Math Operations/Bias', b('-1'), 'Bias', '-1', 'Position', [1300 y0+19 1330 y0+49]);
add_block([m '/PWM/carrier'], b('carrier'), 'Position', [1300 y0+85 1340 y0+115]);
add_block('simulink/Logic and Bit Operations/Relational Operator', b('m > carrier'), 'Operator', '>', ...
    'OutDataTypeStr', 'boolean', 'Position', [1370 y0+15 1400 y0+90]);
add_block('simulink/Logic and Bit Operations/Logical Operator', b('lower'), 'Operator', 'NOT', ...
    'Position', [1430 y0+61 1460 y0+91]);
add_block('simulink/Signal Routing/Mux', b('Mux gates'), 'Inputs', '2', 'Position', [1490 y0+11 1495 y0+101]);
add_block('simulink/Sources/Step', b('enable'), 'Time', 't_en', 'SampleTime', 'Ts', 'Position', [1490 y0+121 1530 y0+151]);
add_block('simulink/Logic and Bit Operations/Logical Operator', b('AND'), 'Operator', 'AND', ...
    'Position', [1550 y0+11 1580 y0+61]);
add_block('simulink/Signal Attributes/Data Type Conversion', b('to double'), 'OutDataTypeStr', 'double', ...
    'Position', [1610 y0+13 1650 y0+33]);
add_block('simulink/Signal Routing/Mux', b('Mux w_meas'), 'Inputs', '2', 'Position', [1630 280 1635 320]);

c = {'Vdc/1', 'Mux meas/1'; 'V_w/1', 'Mux meas/2'; 'I_w/1', 'Mux meas/3'; 'w_m/1', 'Mux meas/4'
     'Mux meas/1', 'Period avg/1'; 'Period avg/1', 'ADC/1'; 'ADC/1', 'Vdc, V_w, I_w, w_m/1'
     'Vdc, V_w, I_w, w_m/1', 'Goto vdc/1'; 'Vdc, V_w, I_w, w_m/2', 'Goto vw/1'
     'Vdc, V_w, I_w, w_m/3', 'Goto iw/1'; 'Vdc, V_w, I_w, w_m/4', 'Goto wm/1'
     'hold until t_en/1', 'error i/1'; 'error i/1', 'PI i_w/1'
     'PI i_w/1', 'Duty/1'; 'Duty/1', 'Compute delay/1'; 'Compute delay/1', 'DAC/1'; 'DAC/1', 'x2/1'; 'x2/1', '-1/1'
     '-1/1', 'm > carrier/1'; 'carrier/1', 'm > carrier/2'; 'm > carrier/1', 'Mux gates/1'
     'm > carrier/1', 'lower/1'; 'lower/1', 'Mux gates/2'
     'Mux gates/1', 'AND/1'; 'enable/1', 'AND/2'; 'AND/1', 'to double/1'; 'to double/1', 'gates/1'
     'Mux w_meas/1', 'w_meas/1'};
for k = 1:size(c, 1)
    add_line(s, c{k, 1}, c{k, 2}, 'autorouting', 'smart');
end
o = portPos(b('Wind MPPT'), 'Outport', 1); i = portPos(b('hold until t_en'), 'Inport', 1);
add_line(s, [o; o(1)+20 o(2); o(1)+20 i(2); i]);
o = portPos(b('run'), 'Outport', 1); i = portPos(b('hold until t_en'), 'Inport', 2);
add_line(s, [o; o(1)+8 o(2); o(1)+8 i(2); i]);                     % short, clear of the [iw] From
localFrom(s, 'wm', 'Wind MPPT', 1); localFrom(s, 'vw', 'Wind MPPT', 2); localFrom(s, 'iw', 'Wind MPPT', 3);
localFrom(s, 'iw', 'error i', 2);
localFrom(s, 'vw', 'Duty', 2); localFrom(s, 'vdc', 'Duty', 3);
localFrom(s, 'vw', 'Mux w_meas', 1); localFrom(s, 'iw', 'Mux w_meas', 2);
l = get_param(b('Wind MPPT'), 'LineHandles'); logAs(l.Outport(1), 'i_w_ref');
set_param(s, 'ContentPreviewEnabled', 'off', 'MaskDisplay', sprintf(['port_label(''input'',1,''Vdc'');port_label(''input'',2,''V_w'');' ...
    'port_label(''input'',3,''I_w'');port_label(''input'',4,''w_m'');port_label(''output'',1,''gates'');port_label(''output'',2,''w meas'');']));
end

%% ======================= DC-DC control: wind share =======================
function modDCDC(s, LIB) %#ok<INUSD>
% P_bat* = P* - V_pv*I_pv - V_w*I_w (+ loss correction); dc_meas gets V_w, I_w:
% [Vdc V_bat I_bat V_pv I_pv V_w I_w].
b = @(n) [s '/' n];
add_block('simulink/Sources/In1', b('w_meas'), 'Port', '7', 'Position', [20 363 50 377]);
lh = get_param(b('Battery share'), 'LineHandles'); delete_line(lh.Inport(lh.Inport > 0));
setScript(b('Battery share'), strjoin({
    'function P_bat = fcn(P_ref, pv_meas, PQ, w_meas, bal_on, Ki_ems, P_corr_max, Tc)'
    '% EMS P* = grid power. The battery delivers what PV and wind do not:'
    '% P_bat* = P* - P_pv - P_wind + P_loss   (bal_on = 1);   P_bat* = P*   (bal_on = 0)'
    '% P_loss: a slow integrator on P* - P_grid (measured by the inverter control)'
    '% covers the converter losses, which P* - P_pv - P_wind alone leaves to the grid.'
    'persistent x'
    'if isempty(x), x = 0; end'
    'P_bat = P_ref - bal_on*(pv_meas(1)*pv_meas(2) + w_meas(1)*w_meas(2)) + x;'
    'x = min(max(x + bal_on*Ki_ems*Tc*(P_ref - PQ(1)), -P_corr_max), P_corr_max);'}, newline), ...
    {'bal_on', 'Ki_ems', 'P_corr_max', 'Tc'});
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b('Battery share'));
ch.ChartUpdate = 'DISCRETE'; ch.SampleTime = 'Tc';
set_param(b('Battery share'), 'Position', [190 175 290 255]);   % below the demux label
add_line(s, 'split P, Q/1', 'Battery share/1', 'autorouting', 'smart');
bs = get_param(b('Battery share'), 'Position');
src = {'pv_meas', 'P, Q grid', 'w_meas'}; xv = bs(1) - [45 25 10];
for k = 1:3                                          % three verticals, no crossings
    o = portPos(b(src{k}), 'Outport', 1); i = portPos(b('Battery share'), 'Inport', k + 1);
    l = add_line(s, [src{k} '/1'], sprintf('Battery share/%d', k + 1));
    set_param(l, 'Points', [o; xv(k) o(2); xv(k) i(2); i]);
end
lg = get_param(b('Goto pvm'), 'LineHandles');
if lg.Inport(1) < 0                                  % the pv_meas branch went with the deleted line
    o = portPos(b('pv_meas'), 'Outport', 1);
    l = add_line(s, 'pv_meas/1', 'Goto pvm/1');
    set_param(l, 'Points', [o; o(1)+15 o(2); o(1)+15 o(2)+25; o(1)+30 o(2)+25]);
end
% the battery share output to the current reference (Battery share moved)
lh = get_param(b('Current reference'), 'LineHandles'); delete_line(lh.Inport(1));
o = portPos(b('Battery share'), 'Outport', 1); i = portPos(b('Current reference'), 'Inport', 1);
l = add_line(s, 'Battery share/1', 'Current reference/1'); set_param(l, 'Points', [o; 320 o(2); 320 i(2); i]);
l = get_param(b('Battery share'), 'LineHandles'); logAs(l.Outport(1), 'P_bat_ref');
% dc_meas mux: ADC, PV and wind measurements
lh = get_param(b('Mux dc_meas'), 'LineHandles'); delete_line(lh.Inport(lh.Inport > 0));
delete_block(b('From pvm'));
set_param(b('Mux dc_meas'), 'Inputs', '3', 'Position', [390 -45 395 25]);
set_param(b('dc_meas'), 'Position', [430 -17 460 -3]);
lh = get_param(b('Mux dc_meas'), 'LineHandles'); delete_line(lh.Outport(lh.Outport > 0));
add_line(s, 'Mux dc_meas/1', 'dc_meas/1', 'autorouting', 'smart');
o = portPos(b('ADC'), 'Outport', 1); i = portPos(b('Mux dc_meas'), 'Inport', 1);
l = add_line(s, 'ADC/1', 'Mux dc_meas/1'); set_param(l, 'Points', [o; 280 o(2); 280 i(2); i]);
o = portPos(b('w_meas'), 'Outport', 1);
add_block('simulink/Signal Routing/Goto', b('Goto wm'), 'GotoTag', 'wm', 'TagVisibility', 'local', ...
    'ShowName', 'off', 'Position', [o(1)+30 o(2)+16 o(1)+80 o(2)+34]);
l = add_line(s, 'w_meas/1', 'Goto wm/1');
set_param(l, 'Points', [o; o(1)+15 o(2); o(1)+15 o(2)+25; o(1)+30 o(2)+25]);
for k = 2:3
    t = {'', 'pvm', 'wm'};
    i = portPos(b('Mux dc_meas'), 'Inport', k);
    add_block('simulink/Signal Routing/From', b(['From ' t{k}]), 'GotoTag', t{k}, ...
        'ShowName', 'off', 'Position', [i(1)-65 i(2)-9 i(1)-20 i(2)+9]);
    add_line(s, ['From ' t{k} '/1'], sprintf('Mux dc_meas/%d', k));
end
set_param(s, 'MaskDisplay', sprintf(['port_label(''input'',1,''Vdc'');port_label(''input'',2,''V_bat'');port_label(''input'',3,''I_bat'');' ...
    'port_label(''input'',4,''P*,Q*'');port_label(''input'',5,''pv meas'');port_label(''input'',6,''P,Q grid'');port_label(''input'',7,''w meas'');' ...
    'port_label(''output'',1,''gates'');port_label(''output'',2,''dc meas'');']));
end

%% ======================= Vdc control: wind power in the feedforward =======================
function modVdc(s)
% The demux grows to 7 outputs (40 apart), V_w*I_w sits under V_pv*I_pv and
% the Q* row moves down.
b = @(n) [s '/' n];
lines = find_system(s, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
delete_line(lines);
dm = b('Vdc, V_bat, I_bat, V_pv, I_pv');
set_param(dm, 'Outputs', '7', 'Position', [90 80 95 360], 'Name', 'Vdc, V_bat, I_bat, V_pv, I_pv, V_w, I_w');
dn = 'Vdc, V_bat, I_bat, V_pv, I_pv, V_w, I_w';
add_block('simulink/Math Operations/Product', b('V_w*I_w'), 'Position', [300 305 330 365]);   % clear of the V_pv*I_pv label
set_param(b('P_dc'), 'Inputs', '+++', 'Position', [380 145 400 335]);
set_param(b('ff_on'), 'Position', [450 225 510 255]);
set_param(b('P*, Q* (EMS)'), 'Position', [20 423 50 437]);
set_param(b('split P, Q'), 'Position', [90 410 95 450]);
set_param(b('P* (DC-DC)'), 'Position', [130 412 145 427]);
set_param(b('Mux'), 'Position', [740 140 745 470]);
o = get_param(b('P*, Q*'), 'Position'); set_param(b('P*, Q*'), 'Position', [820 298 850 312]); %#ok<NASGU>
an = find_system(s, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation');
for h = an(:)'
    a = get_param(h, 'Object');
    if startsWith(a.Text, 'P*'), a.Text = 'P*: used by the DC-DC control (battery share)'; a.Position = [155 408 165 418]; end
end
c = {'dc_meas/1', [dn '/1']; [dn '/1'], 'Energy error/2'
     [dn '/2'], 'V_bat*I_bat/1'; [dn '/3'], 'V_bat*I_bat/2'
     [dn '/4'], 'V_pv*I_pv/1'; [dn '/5'], 'V_pv*I_pv/2'
     [dn '/6'], 'V_w*I_w/1'; [dn '/7'], 'V_w*I_w/2'
     'V_bat*I_bat/1', 'P_dc/1'; 'V_pv*I_pv/1', 'P_dc/2'; 'V_w*I_w/1', 'P_dc/3'; 'P_dc/1', 'ff_on/1'
     't/1', 'Vdc_ref profile/1'; 'Vdc_ref profile/1', 'Energy error/1'; 'Energy error/1', 'PI Vdc/1'
     'PI Vdc/1', 'P*/1'; 'ff_on/1', 'P*/2'; 'P*/1', 'Mux/1'
     'P*, Q* (EMS)/1', 'split P, Q/1'; 'split P, Q/1', 'P* (DC-DC)/1'; 'split P, Q/2', 'Mux/2'; 'Mux/1', 'P*, Q*/1'};
for k = 1:size(c, 1)
    add_line(s, c{k, 1}, c{k, 2}, 'autorouting', 'smart');
end
l = get_param(b('Vdc_ref profile'), 'LineHandles'); logAs(l.Outport(1), 'Vdc_ref');
end

%% ======================= helpers =======================
function localFrom(s, tag, dst, k)
% From block for a local tag, just left of input k of block dst
n = sprintf('%s/From %s %s %d', s, tag, dst, k);
p = portPos([s '/' dst], 'Inport', k);
add_block('simulink/Signal Routing/From', n, 'GotoTag', tag, 'ShowName', 'off', ...
    'Position', [p(1)-55 p(2)-9 p(1)-15 p(2)+9]);
fp = get_param(n, 'PortHandles'); dp = get_param([s '/' dst], 'PortHandles');
add_line(s, fp.Outport(1), dp.Inport(k));
end

function connectIn(m, sub, tags, suffix)
% From blocks in front of each inport of a subsystem
ph = get_param(sub, 'PortHandles');
for k = 1:numel(tags)
    p = get_param(ph.Inport(k), 'Position');
    n = [m '/From ' tags{k} suffix];
    add_block('simulink/Signal Routing/From', n, 'GotoTag', tags{k}, 'ShowName', 'off', ...
        'Position', [p(1)-25-max(45, 8*numel(tags{k})+16) p(2)-10 p(1)-25 p(2)+10]);   % wide enough for [tag]
    fp = get_param(n, 'PortHandles');
    add_line(m, fp.Outport(1), ph.Inport(k));
end
end

function connectGoto(m, sub, k, tag, off)
% Goto below-right of an outport, connected by port handles
ph = get_param(sub, 'PortHandles');
o = get_param(ph.Outport(k), 'Position');
n = [m '/Goto ' tag];
add_block('simulink/Signal Routing/Goto', n, 'GotoTag', tag, 'ShowName', 'off', ...
    'Position', [o(1)+off(1) o(2)+off(2)-8 o(1)+off(1)+max(50, 8*numel(tag)+16) o(2)+off(2)+8]);
gp = get_param(n, 'PortHandles');
add_line(m, ph.Outport(k), gp.Inport(1), 'autorouting', 'smart');
end

function logAs(l, name)
set_param(get_param(l, 'SrcPortHandle'), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', ...
    'DataLoggingName', name);
end

function setScript(b, code, params)
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b);
ch.Script = code;
for k = 1:numel(params)
    dobj = ch.find('-isa', 'Stateflow.Data', 'Name', params{k});
    dobj.Scope = 'Parameter';
end
end

function setSize(b, name, sz)
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b);
d = ch.find('-isa', 'Stateflow.Data', 'Name', name);
d.Props.Array.Size = sz;
end

function p = portPos(b, side, k)
pc = get_param(b, 'PortHandles');
p = get_param(pc.(side)(k), 'Position');
end

function alignPort(b, side, k, target)
p = portPos(b, side, k); pos = get_param(b, 'Position');
dy = target(2) - p(2);
set_param(b, 'Position', pos + [0 dy 0 dy]);
end

function note(m, xy, txt)
a = Simulink.Annotation(m, txt);
a.Position = [xy xy + [10 10]];
a.HorizontalAlignment = 'left';
a.FontSize = 10;
end
