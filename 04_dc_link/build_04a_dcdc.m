function build_04a_dcdc()
%BUILD_04A_DCDC Step 4a: battery behind a bidirectional DC-DC converter, inverter holds Vdc.
% Starts from the step 3b model (Save As) and changes only what step 4a needs:
%   - "Battery + DC link" -> "Battery + DC-DC": battery, inductor L_b, half
%     bridge, DC-link capacitor; outputs Vdc, SOC, V_bat, I_bat
%   - "DC-DC control": period-average measurements, battery current loop,
%     carrier PWM for the half bridge
%   - "Vdc control" inside the Controller, in front of the current controller:
%     P_bat* (EMS) -> P* (inverter) = feedforward + PI on the stored energy
% LCL filter, PLL, current controller and inverter PWM stay as in step 3b.

here = fileparts(mfilename('fullpath'));
d3 = fullfile(here, '..', '03_battery');
m = 'vsi_04a_dcdc'; src = 'vsi_03b_lcl';
nl = newline;

f3 = fullfile(d3, [src '.slx']);
if ~isfile(f3), run(fullfile(d3, 'build_03b_lcl.m')); end
for s = {m, src}, if bdIsLoaded(s{1}), close_system(s{1}, 0); end, end
f = fullfile(here, [m '.slx']);
if isfile(f), delete(f); end
load_system(f3);
save_system(src, f);                         % Save As: the loaded model is now vsi_04a_dcdc
cb = sprintf('run(fullfile(fileparts(get_param(''%s'',''FileName'')), ''params_04a_dcdc.m''));', m);
set_param(m, 'PostLoadFcn', cb, 'InitFcn', cb);
run(fullfile(here, 'params_04a_dcdc.m'));
cellfun(@load_system, {'ee_lib', 'fl_lib', 'nesl_utility'});

LIB.hb   = ['ee_lib/Semiconductors &' nl 'Converters/Half-Bridge' nl '(Ideal, Switching)'];
LIB.L    = 'fl_lib/Electrical/Electrical Elements/Inductor';
LIB.vs   = 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor';
LIB.ps2s = ['nesl_utility/PS-Simulink' nl 'Converter'];
LIB.s2ps = ['nesl_utility/Simulink-PS' nl 'Converter'];
LIB.port = 'nesl_utility/Connection Port';
LIB.pid  = 'simulink/Discrete/Discrete PID Controller';
LIB.mf   = 'simulink/User-Defined Functions/MATLAB Function';
blk = @(name) [m '/' name];

%% ---------------- Battery + DC link -> Battery + DC-DC ----------------
old = blk('Battery + DC link');
pos = get_param(old, 'Position');
lh = get_param(old, 'LineHandles');
delete_line([lh.Outport(lh.Outport > 0), lh.RConn(lh.RConn > 0)]);
delete_block({blk('Goto Vdc'), blk('Goto SOC')});
bat = blk('Battery + DC-DC');
add_block('simulink/Ports & Subsystems/Subsystem', bat, 'Position', [pos(1) pos(2) pos(3) pos(2)+230]);
buildPower(bat, old, LIB);
delete_block(old);
br = blk('Two-Level IGBT Bridge');
pr = get_param(br, 'PortHandles');
alignPort(bat, 'RConn', 1, get_param(pr.RConn(1), 'Position'));
pb = get_param(bat, 'PortHandles');
add_line(m, pb.RConn(1), pr.RConn(1), 'autorouting', 'smart');
add_line(m, pb.RConn(2), pr.RConn(2), 'autorouting', 'smart');

% Vdc, SOC, V_bat, I_bat go out through Goto tags
tags = {'Vdc', 'SOC', 'Vbat', 'Ibat'}; logn = {'Vdc', 'SOC', 'V_bat', 'I_bat'};
for k = 1:4
    o = portPos(bat, 'Outport', k);
    add_block('simulink/Signal Routing/Goto', blk(['Goto ' tags{k}]), 'GotoTag', tags{k}, 'ShowName', 'off', ...
        'Position', [o(1)+15 o(2)-8 o(1)+55 o(2)+8]);
    l = add_line(m, [o; o(1)+15 o(2)]);
    logAs(l, logn{k});
end

%% ---------------- DC-DC control (left of the power stage) ----------------
pi1 = portPos(bat, 'Inport', 1);
dc = blk('DC-DC control');
add_block('simulink/Ports & Subsystems/Subsystem', dc, 'Position', [pi1(1)-200 pi1(2)-60 pi1(1)-80 pi1(2)+60]);
buildDCDC(dc, m, LIB);
alignPort(dc, 'Outport', 1, pi1);
add_line(m, 'DC-DC control/1', 'Battery + DC-DC/1');
tin = {'Vdc', 'Vbat', 'Ibat', 'PQ_bat'};
for k = 1:4
    p = portPos(dc, 'Inport', k);
    add_block('simulink/Signal Routing/From', blk(['From ' tin{k} ' (DC-DC)']), 'GotoTag', tin{k}, ...
        'ShowName', 'off', 'Position', [p(1)-70 p(2)-10 p(1)-25 p(2)+10]);
    add_line(m, [p(1)-25 p(2); p]);
end
o = portPos(dc, 'Outport', 2);
add_block('simulink/Signal Routing/Goto', blk('Goto dc_meas'), 'GotoTag', 'dc_meas', 'ShowName', 'off', ...
    'Position', [o(1)+15 o(2)+20 o(1)+87 o(2)+36]);
pg = get_param(blk('Goto dc_meas'), 'PortHandles'); pd = get_param(dc, 'PortHandles');
add_line(m, pd.Outport(2), pg.Inport(1), 'autorouting', 'smart');

%% ---------------- EMS commands -> PQ_bat ----------------
% The EMS row is unchanged; its P* is now the battery power. The line into the
% controller gets a branch to a Goto for the DC-DC controller.
ctrl = blk('Controller');
qc = blk('Q comp.');
lq = get_param(qc, 'LineHandles'); lq = lq.Outport(1);
logAs(lq, 'PQ_bat');
po = portPos(qc, 'Outport', 1); qp = get_param(qc, 'Position');   % Q comp. is mirrored: output on its left
xb = po(1) - 8; yb = qp(4) + 38;                                     % below the block name
add_block('simulink/Signal Routing/Goto', blk('Goto PQ_bat'), 'GotoTag', 'PQ_bat', 'ShowName', 'off', ...
    'Position', [qp(1) yb-8 qp(1)+66 yb+8]);
pg = get_param(blk('Goto PQ_bat'), 'PortHandles'); pq = get_param(qc, 'PortHandles');
lb = add_line(m, pq.Outport(1), pg.Inport(1));     % port handles: a line drawn by coordinates does not attach to the Goto
set_param(lb, 'Points', [po; xb po(2); xb yb; qp(1) yb]);           % branch off the line into the controller

%% ---------------- Controller: Vdc control in front of the current controller ----------------
cp = get_param(ctrl, 'Position');
set_param(ctrl, 'Position', [cp(1) cp(2) cp(3) cp(2) + (cp(4)-cp(2))*5/4]);   % room for inport 5, ports 1-4 stay
addVdcControl(ctrl, LIB);
p5 = portPos(ctrl, 'Inport', 5);
add_block('simulink/Signal Routing/From', blk('From dc_meas'), 'GotoTag', 'dc_meas', 'ShowName', 'off', ...
    'BlockMirror', 'on', 'Position', [p5(1)+25 p5(2)-10 p5(1)+80 p5(2)+10]);
add_line(m, [p5(1)+25 p5(2); p5]);
% Signal sizes: the current controller's anti-windup loop cannot resolve them on
% its own once P* no longer comes straight from the EMS, so they are fixed here.
set_param([ctrl '/dc_meas'], 'PortDimensions', '3');
set_param([ctrl '/Vdc control/dc_meas'], 'PortDimensions', '3');
set_param([ctrl '/Vdc control/P_bat*, Q*'], 'PortDimensions', '2');
set_param([dc '/P*, Q*'], 'PortDimensions', '2');
setSize([ctrl '/Current controller/Current reference'], 'idq_ref', '[2 1]');
setSize([ctrl '/Vdc control/Energy error'], 'e', '1');
setSize([dc '/Current reference'], 'i_ref', '1');
setSize([dc '/Duty'], 'd', '1');

%% ---------------- vabc_ref: route over the taller power-stage block ----------------
lp = get_param(blk('PWM'), 'LineHandles'); lv = lp.Inport(1);
pts = get_param(lv, 'Points'); bp = get_param(bat, 'Position'); yt = bp(2) - 25;
fr = find_system(m, 'SearchDepth', 1, 'BlockType', 'From');      % around the far left, as in step 4b
xl = min(cellfun(@(x) getfield(get_param(x, 'Position'), {1}), fr)) - 30; %#ok<GFLD>
set_param(lv, 'Points', [pts(1, :); xl pts(1, 2); xl yt; pts(end, 1)-20 yt; pts(end, 1)-20 pts(end, 2); pts(end, :)]);

%% ---------------- Notes ----------------
for h = find_system(m, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation')'
    delete(get_param(h, 'Object'));
end
dpos = get_param(dc, 'Position');
ppos = get_param(blk('PWM'), 'Position');
gr = get_param(blk('Ground'), 'Position'); gn = portPos(blk('Programmable Grid'), 'LConn', 1);
xr = getfield(portPos(blk('PCC V-I'), 'RConn', 1), {1}); %#ok<GFLD>
y3 = getfield(portPos(ctrl, 'Inport', 3), {2}); %#ok<GFLD>
note(m, [dpos(1)-80 min(ppos(2), dpos(2))-150], sprintf(['Step 4a - Battery behind a bidirectional DC-DC converter; the inverter holds the DC-link voltage\n' ...
    'Battery: 150 LFP cells, 42 Ah (20 kWh), 480-503 V. Half bridge + L_b = 5 mH boosts it to Vdc_ref = 750 V.\n' ...
    'DC-DC control: battery current loop (P_bat* from the EMS / SOC limits).\n' ...
    'Controller: Vdc control (PI on C*Vdc^2/2 + battery power feedforward) sets the inverter P*; Q* still comes from the EMS.']));
note(m, [gr(3)+130 gn(2)+25],sprintf('Every Simscape network needs\none Solver Configuration (f(x)=0)'));
note(m, [xr+110 y3-35], sprintf(['EMS -> SOC limits -> Q comp.: P* is now the\n' ...
    'battery power (DC-DC), Q* goes to the inverter.']));

set_param(m, 'ZoomFactor', 'FitSystem');
save_system(m, f);
fprintf('Saved %s\n', f);
end

%% ======================= subsystems =======================
function buildPower(s, old, LIB)
% gates -> half bridge;  midpoint ~ -> L_b -> I_bat sensor -> battery (+)
% half bridge + / - -> DC-link rails -> C_dc, Vdc sensor -> ports + / -
% BMS blocks (SOC by coulomb counting) are copied from the step 3 subsystem.
delete_line(s, 'In1/1', 'Out1/1');
b = @(n) [s '/' n];
o = @(n) [old '/' n];                    % blocks copied from the step 3 subsystem
P = @(blk, side, k) portPos(b(blk), side, k);
yp = 110; yn = 360;                                   % + and - rails

set_param(b('In1'), 'Name', 'gates', 'Position', [20 183 50 197]);
add_block(LIB.s2ps, b('gates S-PS'), 'Position', [90 180 120 200], 'FilteringAndDerivatives', 'zero');
add_block(LIB.hb, b('Half bridge'), 'Position', [170 170 238 238], ...
    'device_type', 'ee.enum.converters.switches.igbt', 'igbt_Vth', '0.5', ...   % (the inverter's
    ...                                              % switchingdevice enum would select a GTO here)
    'igbt_Ron', 'Ron_sw', 'igbt_Vf', 'Vf_sw', ...
    'diode_param', 'ee.enum.include.yes', ...          % antiparallel diodes (off by default: with both
    'diode_ModelType', 'ee.enum.converters.diodeModelType.pwl', ...   % switches off L_b had no path)
    'diode_Ron', 'Ron_sw', 'diode_Vf', 'Vf_sw');
add_block(LIB.L, b('L_b'), 'Position', [290 190 330 220], 'l', 'L_b', 'r', 'R_b', 'i_L_specify', 'on', 'i_L', '0');
% sensor turned round: + on the battery side, so discharge (battery -> link) is positive as in step 3
add_block(o('I_bat sensor'), b('I_bat sensor'), 'Position', [370 185 410 225], 'Orientation', 'left');
add_block(o('Battery'), b('Battery'), 'Position', [470 260 510 320]);
add_block(LIB.vs, b('V_bat sensor'), 'Position', [560 260 600 320]);
add_block(o('C_dc'), b('C_dc'), 'Position', [660 210 690 250]);
add_block(o('Vdc sensor'), b('Vdc sensor'), 'Position', [740 200 780 260]);
add_block(LIB.port, b('+'), 'Side', 'Right', 'Position', [880 0 910 14]);
add_block(LIB.port, b('-'), 'Side', 'Right', 'Position', [880 0 910 14]);
% signals: I_bat -> SOC along the top, voltages below the - rail
add_block(o('I PS-S'), b('I PS-S'), 'Position', [440 30 470 50]);
add_block(o('Ah to SOC'), b('Ah to SOC'), 'Position', [560 25 630 55]);
add_block(o('BMS: coulomb counting'), b('BMS: coulomb counting'), 'Position', [670 20 710 60]);
add_block(LIB.ps2s, b('Vbat PS-S'), 'Position', [600 400 630 420]);
add_block(o('Vdc PS-S'), b('Vdc PS-S'), 'Position', [780 400 810 420]);
set_param(b('Out1'), 'Name', 'Vdc', 'Position', [940 403 970 417]);
add_block('simulink/Sinks/Out1', b('SOC'), 'Port', '2', 'Position', [940 33 970 47]);
add_block('simulink/Sinks/Out1', b('V_bat'), 'Port', '3', 'Position', [940 443 970 457]);
add_block('simulink/Sinks/Out1', b('I_bat'), 'Port', '4', 'Position', [940 73 970 87]);

% snap the inline elements onto the battery rail (y of the midpoint ~)
ym = getfield(P('Half bridge', 'RConn', 1), {2}); %#ok<GFLD>
alignPort(b('gates S-PS'), 'RConn', 1, P('Half bridge', 'LConn', 1));
alignPort(b('gates'), 'Outport', 1, P('gates S-PS', 'Inport', 1));
alignPort(b('L_b'), 'LConn', 1, [0 ym]);
alignPort(b('I_bat sensor'), 'RConn', 2, [0 ym]);
alignPort(b('+'), 'RConn', 1, [0 yp]);
alignPort(b('-'), 'RConn', 1, [0 yn]);

% gate and battery path
add_line(s, 'gates/1', 'gates S-PS/1');
add_line(s, [P('gates S-PS', 'RConn', 1); P('Half bridge', 'LConn', 1)]);
add_line(s, [P('Half bridge', 'RConn', 1); P('L_b', 'LConn', 1)]);
add_line(s, [P('L_b', 'RConn', 1); P('I_bat sensor', 'RConn', 2)]);
io = P('I_bat sensor', 'LConn', 1); bt = P('Battery', 'LConn', 1); vb = P('V_bat sensor', 'LConn', 1);
add_line(s, [io; vb(1) io(2); vb]);           % battery rail to the voltage sensor ...
add_line(s, [bt(1) io(2); bt]);               % ... and a branch down to the battery +
% + rail: half bridge + -> capacitor, voltage sensor -> port
hp = P('Half bridge', 'LConn', 3); ep = P('+', 'RConn', 1);
add_line(s, [hp; hp(1) yp; ep]);
c = P('C_dc', 'LConn', 1); add_line(s, [c(1) yp; c]);
v = P('Vdc sensor', 'LConn', 1); add_line(s, [v(1) yp; v]);
% - rail: half bridge - -> battery -, sensors, capacitor -> port
hm = P('Half bridge', 'RConn', 2); em = P('-', 'RConn', 1);
add_line(s, [hm; hm(1) yn; em]);
for x = {P('Battery', 'RConn', 1), P('V_bat sensor', 'RConn', 2), P('C_dc', 'RConn', 1), P('Vdc sensor', 'RConn', 2)}
    add_line(s, [x{1}; x{1}(1) yn]);
end
% name beside the half bridge: below it the - connection would run through the text
hb = get_param(b('Half bridge'), 'Position'); set_param(b('Half bridge'), 'ShowName', 'off');
an = Simulink.Annotation(s, 'Half bridge'); an.Position = [hb(3)+6 hb(4)-2 hb(3)+16 hb(4)+8]; an.HorizontalAlignment = 'left';
% signals
ps = get_param(b('I_bat sensor'), 'PortHandles'); pp = get_param(b('I PS-S'), 'PortHandles');
add_line(s, ps.RConn(1), pp.LConn(1), 'autorouting', 'smart');
li = add_line(s, 'I PS-S/1', 'Ah to SOC/1');
add_line(s, 'Ah to SOC/1', 'BMS: coulomb counting/1');
add_line(s, 'BMS: coulomb counting/1', 'SOC/1');
ipo = portPos(b('I PS-S'), 'Outport', 1); io4 = portPos(b('I_bat'), 'Inport', 1);
add_line(s, [ipo(1)+40 ipo(2); ipo(1)+40 io4(2); io4]);
set_param(li, 'Name', 'I_bat');
vv = P('V_bat sensor', 'RConn', 1); vp = P('Vbat PS-S', 'LConn', 1);
add_line(s, [vv; vv(1) vp(2); vp]);
add_line(s, 'Vbat PS-S/1', 'V_bat/1', 'autorouting', 'smart');
vv = P('Vdc sensor', 'RConn', 1); vp = P('Vdc PS-S', 'LConn', 1);
add_line(s, [vv; vv(1) vp(2); vp]);
add_line(s, 'Vdc PS-S/1', 'Vdc/1', 'autorouting', 'smart');

set_param(s, 'ContentPreviewEnabled', 'off', 'MaskDisplay', sprintf(['port_label(''input'',1,''gates'');port_label(''output'',1,''Vdc'');port_label(''output'',2,''SOC'');' ...
    'port_label(''output'',3,''V_bat'');port_label(''output'',4,''I_bat'');' ...
    'port_label(''rconn'',1,''+'');port_label(''rconn'',2,''-'');']));
end

function buildDCDC(s, m, LIB)
% [Vdc, V_bat, I_bat] -> period average -> ADC (Tc) -> battery current loop -> duty
% -> compute delay -> carrier PWM (same carrier as the inverter) -> gates [upper; lower]
delete_line(s, 'In1/1', 'Out1/1');
b = @(n) [s '/' n];
set_param(b('In1'), 'Name', 'Vdc', 'Position', [20 43 50 57]);
add_block('simulink/Sources/In1', b('V_bat'), 'Port', '2', 'Position', [20 83 50 97]);
add_block('simulink/Sources/In1', b('I_bat'), 'Port', '3', 'Position', [20 123 50 137]);
add_block('simulink/Sources/In1', b('P*, Q*'), 'Port', '4', 'Position', [20 213 50 227]);
set_param(b('Out1'), 'Name', 'gates', 'Position', [1440 163 1470 177]);
add_block('simulink/Sinks/Out1', b('dc_meas'), 'Port', '2', 'Position', [330 -7 360 7]);   % next to the ADC

% measurements: average over one carrier period, sampled at Tc (as for the AC side)
add_block('simulink/Signal Routing/Mux', b('Mux meas'), 'Inputs', '3', 'Position', [90 35 95 145]);
add_block('simulink/Discrete/Discrete FIR Filter', b('Period avg'), 'Coefficients', 'b_avg', ...
    'SampleTime', 'Ts', 'Position', [130 75 190 105]);
add_block('simulink/Signal Attributes/Rate Transition', b('ADC'), 'OutPortSampleTime', 'Tc', ...
    'Position', [220 75 260 105]);
add_block('simulink/Signal Routing/Demux', b('Vdc, V_bat, I_bat'), 'Outputs', '3', 'Position', [300 35 305 145]);
add_block('simulink/Signal Routing/Demux', b('split P, Q'), 'Outputs', '2', 'Position', [90 200 95 240]);
add_block('simulink/Sinks/Terminator', b('Q* (inverter)'), 'Position', [200 225 215 240]);

% battery current reference and PI
add_block(LIB.mf, b('Current reference'), 'Position', [360 150 470 200]);
setScript(b('Current reference'), strjoin({
    'function i_ref = fcn(P_ref, V_bat, I_bat_max)'
    '% i_bat* = P_bat*/V_bat, within the battery current limit'
    'i_ref = P_ref/max(V_bat, 100);'
    'i_ref = min(max(i_ref, -I_bat_max), I_bat_max);'}, newline), {'I_bat_max'});
add_block('simulink/Math Operations/Sum', b('error'), 'Inputs', '+-', 'IconShape', 'rectangular', ...
    'Position', [510 162 530 214]);
add_block(LIB.pid, b('PI i_bat'), 'Position', [570 128 650 188], ...
    'Controller', 'PI', 'P', 'Kp_b', 'I', 'Ki_b', 'SampleTime', 'Tc', 'IntegratorMethod', 'Forward Euler', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'Vdc_ref/2', 'LowerSaturationLimit', '-Vdc_ref/2', ...
    'AntiWindupMode', 'clamping');
add_block(LIB.mf, b('Duty'), 'Position', [700 124 800 226]);
setScript(b('Duty'), strjoin({
    'function d = fcn(v_L, V_bat, Vdc)'
    '% L_b di_bat/dt = V_bat - d*Vdc: the PI gives the inductor voltage v_L,'
    '% V_bat is fed forward and the division by Vdc removes the DC-link voltage.'
    'd = (V_bat - v_L)/max(Vdc, 1);'
    'd = min(max(d, 0), 1);'}, newline), {});
add_block('simulink/Discrete/Unit Delay', b('Compute delay'), 'SampleTime', 'Tc', ...
    'InitialCondition', 'Vbat0/Vdc_ref', 'Position', [840 160 880 190]);
add_block('simulink/Signal Attributes/Rate Transition', b('DAC'), 'OutPortSampleTime', 'Ts', ...
    'Deterministic', 'off', 'Position', [910 160 950 190]);

% carrier PWM: upper switch on while 2d - 1 > carrier (duty d), lower = NOT upper
add_block('simulink/Math Operations/Gain', b('x2'), 'Gain', '2', 'Position', [980 160 1010 190]);
add_block('simulink/Math Operations/Bias', b('-1'), 'Bias', '-1', 'Position', [1030 160 1060 190]);
add_block([m '/PWM/carrier'], b('carrier'), 'Position', [1030 220 1070 250]);
add_block('simulink/Logic and Bit Operations/Relational Operator', b('m > carrier'), 'Operator', '>', ...
    'OutDataTypeStr', 'boolean', 'Position', [1100 155 1130 230]);
add_block('simulink/Logic and Bit Operations/Logical Operator', b('lower'), 'Operator', 'NOT', ...
    'Position', [1160 200 1190 230]);
add_block('simulink/Signal Routing/Mux', b('Mux gates'), 'Inputs', '2', 'Position', [1220 150 1225 240]);
add_block('simulink/Sources/Step', b('enable'), 'Time', 't_en', 'SampleTime', 'Ts', 'Position', [1220 260 1260 290]);
add_block('simulink/Logic and Bit Operations/Logical Operator', b('AND'), 'Operator', 'AND', ...
    'Position', [1290 150 1320 200]);
add_block('simulink/Signal Attributes/Data Type Conversion', b('to double'), 'OutDataTypeStr', 'double', ...
    'Position', [1350 160 1400 180]);

% room for the From blocks in front of Current reference, error and Duty
sh = {'Current reference', 40; 'error', 90; 'PI i_bat', 100; 'Duty', 160; 'Compute delay', 160
      'DAC', 160; 'x2', 160; '-1', 160; 'carrier', 160; 'm > carrier', 160; 'lower', 160
      'Mux gates', 160; 'enable', 160; 'AND', 160; 'to double', 160; 'gates', 160};
for k = 1:size(sh, 1)
    set_param(b(sh{k, 1}), 'Position', get_param(b(sh{k, 1}), 'Position') + sh{k, 2}*[1 0 1 0]);
end

c = {'Vdc/1', 'Mux meas/1'; 'V_bat/1', 'Mux meas/2'; 'I_bat/1', 'Mux meas/3'
     'Mux meas/1', 'Period avg/1'; 'Period avg/1', 'ADC/1'; 'ADC/1', 'Vdc, V_bat, I_bat/1'
     'P*, Q*/1', 'split P, Q/1'; 'split P, Q/2', 'Q* (inverter)/1'
     'Current reference/1', 'error/1'; 'error/1', 'PI i_bat/1'
     'Duty/1', 'Compute delay/1'; 'Compute delay/1', 'DAC/1'; 'DAC/1', 'x2/1'; 'x2/1', '-1/1'
     '-1/1', 'm > carrier/1'; 'carrier/1', 'm > carrier/2'; 'm > carrier/1', 'Mux gates/1'
     'm > carrier/1', 'lower/1'; 'lower/1', 'Mux gates/2'
     'Mux gates/1', 'AND/1'; 'enable/1', 'AND/2'; 'AND/1', 'to double/1'; 'to double/1', 'gates/1'};
for k = 1:size(c, 1)
    add_line(s, c{k, 1}, c{k, 2}, 'autorouting', 'smart');
end
% measurements -> local tags, From blocks in front of their consumers (no lines across the loop)
tags = {'vdc', 'vbat', 'ibat'};
for k = 1:3
    p = portPos(b('Vdc, V_bat, I_bat'), 'Outport', k);
    add_block('simulink/Signal Routing/Goto', b(['Goto ' tags{k}]), 'GotoTag', tags{k}, 'ShowName', 'off', ...
        'TagVisibility', 'local', 'Position', [p(1)+30 p(2)-9 p(1)+80 p(2)+9]);
    add_line(s, sprintf('Vdc, V_bat, I_bat/%d', k), ['Goto ' tags{k} '/1']);
end
localFrom(s, 'vbat', 'Current reference', 2); localFrom(s, 'ibat', 'error', 2);
localFrom(s, 'vbat', 'Duty', 2); localFrom(s, 'vdc', 'Duty', 3);
o = portPos(b('split P, Q'), 'Outport', 1); i = portPos(b('Current reference'), 'Inport', 1);
l = add_line(s, 'split P, Q/1', 'Current reference/1'); set_param(l, 'Points', [o; 280 o(2); 280 i(2); i]);
o = portPos(b('PI i_bat'), 'Outport', 1); i = portPos(b('Duty'), 'Inport', 1);
l = add_line(s, 'PI i_bat/1', 'Duty/1'); set_param(l, 'Points', [o; 775 o(2); 775 i(2); i]);
o = portPos(b('ADC'), 'Outport', 1); i = portPos(b('dc_meas'), 'Inport', 1);
l = add_line(s, 'ADC/1', 'dc_meas/1'); set_param(l, 'Points', [o; 280 o(2); 280 i(2); i]);
l = get_param(b('Current reference'), 'LineHandles'); logAs(l.Outport(1), 'i_bat_ref');
l = get_param(b('Duty'), 'LineHandles'); logAs(l.Outport(1), 'd');
set_param(s, 'ContentPreviewEnabled', 'off', 'MaskDisplay', sprintf(['port_label(''input'',1,''Vdc'');port_label(''input'',2,''V_bat'');port_label(''input'',3,''I_bat'');' ...
    'port_label(''input'',4,''P*,Q*'');port_label(''output'',1,''gates'');port_label(''output'',2,''dc meas'');']));
end

function addVdcControl(c, LIB)
% Controller: PQ_ref (EMS: P_bat*, Q*) -> Vdc control -> Current controller (inverter P*, Q*)
b = @(n) [c '/' n];
add_block('simulink/Sources/In1', b('dc_meas'), 'Port', '5');
cc = b('Current controller');
lh = get_param(cc, 'LineHandles'); delete_line(lh.Inport(3));
p3 = portPos(cc, 'Inport', 3);
v = b('Vdc control');
add_block('simulink/Ports & Subsystems/Subsystem', v, 'Position', [220 p3(2)-15 400 p3(2)+30]);   % ports 15 apart: fits between PQ_ref and Vdc
buildVdc(v, LIB);
alignPort(v, 'Inport', 1, p3);
add_line(c, 'PQ_ref/1', 'Vdc control/1');
i2 = portPos(v, 'Inport', 2);   % dc_meas sits right in front of its port: no line across Vdc
set_param(b('dc_meas'), 'Position', [20 i2(2)-7 50 i2(2)+7], 'ShowName', 'off');   % labelled by the port of Vdc control
set_param(b('PQ_ref'), 'NamePlacement', 'alternate');   % its name above, dc_meas right below it
add_line(c, 'dc_meas/1', 'Vdc control/2');
o = portPos(v, 'Outport', 1);
l = add_line(c, [o; round((o(1)+p3(1))/2) o(2); round((o(1)+p3(1))/2) p3(2); p3]);
logAs(l, 'PQ_inv');
end

function buildVdc(s, LIB)
% P* (inverter) = ff_on*V_bat*I_bat + PI(C_dc/2*(Vdc^2 - Vdc_ref^2)),  Q* passes
% Layout: energy loop along the top, power feedforward in the middle, Q* along
% the bottom. The demux outputs are 40 apart; step 4b adds two more below.
delete_line(s, 'In1/1', 'Out1/1');
b = @(n) [s '/' n];
set_param(b('In1'), 'Name', 'P_bat*, Q*', 'Position', [20 333 50 347]);
add_block('simulink/Sources/In1', b('dc_meas'), 'Port', '2', 'Position', [20 133 50 147]);
set_param(b('Out1'), 'Name', 'P*, Q*', 'Position', [820 253 850 267]);
add_block('simulink/Signal Routing/Demux', b('Vdc, V_bat, I_bat'), 'Outputs', '3', 'Position', [90 80 95 200]);
add_block('simulink/Signal Routing/Demux', b('split P, Q'), 'Outputs', '2', 'Position', [90 320 95 360]);
add_block('simulink/Sinks/Terminator', b('P_bat* (DC-DC)'), 'ShowName', 'off', 'Position', [130 322 145 337]);
add_block('simulink/Sources/Digital Clock', b('t'), 'SampleTime', 'Tc', 'Position', [120 21 150 39]);
add_block('simulink/Lookup Tables/1-D Lookup Table', b('Vdc_ref profile'), 'Position', [180 10 240 50], ...
    'BreakpointsForDimension1', 't_V', 'Table', 'V_V', 'ExtrapMethod', 'Clip');
add_block(LIB.mf, b('Energy error'), 'Position', [300 15 400 75]);
setScript(b('Energy error'), strjoin({
    'function e = fcn(Vdc_ref, Vdc, C_dc)'
    '% The DC link stores W = C*Vdc^2/2 and dW/dt = P_in - P_out: in terms of'
    '% energy the plant is a pure integrator, whatever the operating voltage.'
    '% e > 0: too much energy on the link -> the inverter exports more.'
    'e = C_dc/2*(Vdc^2 - Vdc_ref^2);'}, newline), {'C_dc'});
add_block(LIB.pid, b('PI Vdc'), 'Position', [450 15 530 75], ...
    'Controller', 'PI', 'P', 'Kp_v', 'I', 'Ki_v', 'SampleTime', 'Tc', 'IntegratorMethod', 'Forward Euler', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'S_rated', 'LowerSaturationLimit', '-S_rated', ...
    'AntiWindupMode', 'clamping');
add_block('simulink/Math Operations/Product', b('V_bat*I_bat'), 'Position', [300 125 330 195], 'NamePlacement', 'alternate');
add_block('simulink/Math Operations/Gain', b('ff_on'), 'Gain', 'ff_on', 'Position', [450 145 510 175]);
add_block('simulink/Math Operations/Sum', b('P*'), 'Inputs', '++', 'IconShape', 'rectangular', ...
    'Position', [620 40 640 190]);
add_block('simulink/Signal Routing/Mux', b('Mux'), 'Inputs', '2', 'Position', [740 140 745 380]);   % Q* enters below the feedforward rows
c = {'dc_meas/1', 'Vdc, V_bat, I_bat/1'; 'P_bat*, Q*/1', 'split P, Q/1'
     'split P, Q/1', 'P_bat* (DC-DC)/1'; 't/1', 'Vdc_ref profile/1'
     'Vdc_ref profile/1', 'Energy error/1'; 'Vdc, V_bat, I_bat/1', 'Energy error/2'
     'Energy error/1', 'PI Vdc/1'; 'Vdc, V_bat, I_bat/2', 'V_bat*I_bat/1'; 'Vdc, V_bat, I_bat/3', 'V_bat*I_bat/2'
     'V_bat*I_bat/1', 'ff_on/1'; 'PI Vdc/1', 'P*/1'; 'ff_on/1', 'P*/2'
     'P*/1', 'Mux/1'; 'split P, Q/2', 'Mux/2'; 'Mux/1', 'P*, Q*/1'};
for k = 1:size(c, 1)
    add_line(s, c{k, 1}, c{k, 2}, 'autorouting', 'smart');
end
a = Simulink.Annotation(s, 'P_bat*: used by the DC-DC control');
a.Position = [155 318 165 328]; a.HorizontalAlignment = 'left';
l = get_param(b('Vdc_ref profile'), 'LineHandles'); logAs(l.Outport(1), 'Vdc_ref');
set_param(s, 'ContentPreviewEnabled', 'off', 'MaskDisplay', sprintf([ ...
    'port_label(''input'',1,''P_bat*,Q*'');port_label(''input'',2,''dc meas'');port_label(''output'',1,''P*,Q*'');']));
end

%% ======================= helpers =======================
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

function localFrom(s, tag, dst, k)
% From block for a local tag, just left of input k of block dst
n = sprintf('%s/From %s %s %d', s, tag, dst, k);
p = portPos([s '/' dst], 'Inport', k);
add_block('simulink/Signal Routing/From', n, 'GotoTag', tag, 'ShowName', 'off', ...
    'Position', [p(1)-55 p(2)-9 p(1)-15 p(2)+9]);
fp = get_param(n, 'PortHandles'); dp = get_param([s '/' dst], 'PortHandles');
add_line(s, fp.Outport(1), dp.Inport(k));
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
