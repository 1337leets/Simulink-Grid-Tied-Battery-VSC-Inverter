function build_04b_pv()
%BUILD_04B_PV Step 4b: PV array + boost converter (MPPT) on the step 4a DC link.
% Starts from the step 4a model (Save As) and changes only what step 4b needs:
%   - "Battery + DC-DC" -> "DC link: battery + PV": a second half bridge with
%     L_pv, C_pv and the PV string on the same DC-link rails; outputs V_pv, I_pv
%   - "PV control": period-average measurements, MPPT (perturb and observe),
%     PV voltage loop, PV current loop, carrier PWM
%   - "DC-DC control": the EMS P* is now the grid power; the battery takes
%     P_bat* = P* - P_pv ("Battery share")
%   - "Vdc control": the feedforward adds the PV power to the battery power
% Inverter, LCL filter, PLL and current controller stay as in step 4a.

here = fileparts(mfilename('fullpath'));
m = 'vsi_04b_pv'; src = 'vsi_04a_dcdc';
nl = newline;

f4 = fullfile(here, [src '.slx']);
if ~isfile(f4), build_04a_dcdc; end
for s = {m, src}, if bdIsLoaded(s{1}), close_system(s{1}, 0); end, end
f = fullfile(here, [m '.slx']);
if isfile(f), delete(f); end
load_system(f4);
save_system(src, f);                         % Save As: the loaded model is now vsi_04b_pv
cb = sprintf('run(fullfile(fileparts(get_param(''%s'',''FileName'')), ''params_04b_pv.m''));', m);
set_param(m, 'PostLoadFcn', cb, 'InitFcn', cb);
run(fullfile(here, 'params_04b_pv.m'));
cellfun(@load_system, {'ee_lib', 'fl_lib', 'nesl_utility'});

LIB.hb   = ['ee_lib/Semiconductors &' nl 'Converters/Half-Bridge' nl '(Ideal, Switching)'];
LIB.pv   = 'ee_lib/Sources/Solar Cell';
LIB.L    = 'fl_lib/Electrical/Electrical Elements/Inductor';
LIB.C    = 'fl_lib/Electrical/Electrical Elements/Capacitor';
LIB.vs   = 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor';
LIB.cs   = 'fl_lib/Electrical/Electrical Sensors/Current Sensor';
LIB.ps2s = ['nesl_utility/PS-Simulink' nl 'Converter'];
LIB.s2ps = ['nesl_utility/Simulink-PS' nl 'Converter'];
LIB.port = 'nesl_utility/Connection Port';
LIB.pid  = 'simulink/Discrete/Discrete PID Controller';
LIB.mf   = 'simulink/User-Defined Functions/MATLAB Function';
blk = @(name) [m '/' name];

%% ---------------- free the top-left area ----------------
dcs = blk('Battery + DC-DC');
dc  = blk('DC-DC control');
h = [];
for b = {dcs, dc, blk('PWM')}
    lh = get_param(b{1}, 'LineHandles');
    h = [h, lh.Inport, lh.Outport, lh.LConn, lh.RConn]; %#ok<AGROW>
end
delete_line(unique(h(h > 0)));
delete_block([cellfun(@(t) blk(['Goto ' t]), {'Vdc', 'SOC', 'Vbat', 'Ibat', 'dc_meas'}, 'UniformOutput', false), ...
    cellfun(@(t) blk(['From ' t ' (DC-DC)']), {'Vdc', 'Vbat', 'Ibat', 'PQ_bat'}, 'UniformOutput', false), ...
    {blk('From Vdc (PWM)')}]);

%% ---------------- EMS: P* is now the grid power ----------------
g = blk('Goto PQ_bat');
set_param(g, 'GotoTag', 'PQ_ems', 'Name', 'Goto PQ_ems');
lh = get_param(blk('Q comp.'), 'LineHandles'); logAs(lh.Outport(1), 'PQ_ems');

%% ---------------- DC link: battery + PV ----------------
set_param(dcs, 'Name', 'DC link: battery + PV');
dcs = blk('DC link: battery + PV');
addPV(dcs, LIB);
pr = get_param(blk('Two-Level IGBT Bridge'), 'PortHandles');
pos = get_param(dcs, 'Position');
set_param(dcs, 'Position', [pos(1) 0 pos(3) 330]);            % 6 outputs + 2 rails on the right
alignPort(dcs, 'RConn', 1, get_param(pr.RConn(1), 'Position'));
pb = get_param(dcs, 'PortHandles');
add_line(m, pb.RConn(1), pr.RConn(1), 'autorouting', 'smart');
add_line(m, pb.RConn(2), pr.RConn(2), 'autorouting', 'smart');
tags = {'Vdc', 'SOC', 'Vbat', 'Ibat', 'Vpv', 'Ipv'}; logn = {'Vdc', 'SOC', 'V_bat', 'I_bat', 'V_pv', 'I_pv'};
for k = 1:6
    o = portPos(dcs, 'Outport', k);
    add_block('simulink/Signal Routing/Goto', blk(['Goto ' tags{k}]), 'GotoTag', tags{k}, 'ShowName', 'off', ...
        'Position', [o(1)+15 o(2)-8 o(1)+55 o(2)+8]);
    gp = get_param(blk(['Goto ' tags{k}]), 'PortHandles');
    l = add_line(m, pb.Outport(k), gp.Inport(1));
    logAs(l, logn{k});
end

%% ---------------- measured grid power for the EMS correction ----------------
ctrl = blk('Controller');
add_block('simulink/Signal Routing/Goto', [ctrl '/Goto PQ_meas'], 'GotoTag', 'PQ_meas', ...
    'TagVisibility', 'global', 'ShowName', 'off', 'Position', [985 331 1045 349]);
cc = get_param([ctrl '/Current controller'], 'PortHandles'); gq = get_param([ctrl '/Goto PQ_meas'], 'PortHandles');
o3 = get_param(cc.Outport(3), 'Position');
l = add_line(ctrl, cc.Outport(3), gq.Inport(1));
set_param(l, 'Points', [o3; 960 o3(2); 960 340; 985 340]);

%% ---------------- DC-DC control: battery share ----------------
modDCDC(dc, LIB);
pos = get_param(dc, 'Position') - [30 0 30 0];   % room for the [dc_meas] / [pv_meas] Gotos before the DC link
set_param(dc, 'Position', [pos(1) 0 pos(3) 170], 'NamePlacement', 'alternate');   % name on top: PV control sits right below
alignPort(dc, 'Outport', 1, portPos(dcs, 'Inport', 1));
connectIn(m, dc, {'Vdc', 'Vbat', 'Ibat', 'PQ_ems', 'pv_meas', 'PQ_meas'}, ' (DC-DC)');
connectGoto(m, dc, 2, 'dc_meas', [15 25]);
pd = get_param(dc, 'PortHandles'); add_line(m, pd.Outport(1), pb.Inport(1));

%% ---------------- PV control ----------------
pvc = blk('PV control');
add_block('simulink/Ports & Subsystems/Subsystem', pvc, 'Position', [pos(1) 0 pos(3) 120]);
buildPVctrl(pvc, m, LIB);
alignPort(pvc, 'Outport', 1, portPos(dcs, 'Inport', 2));
connectIn(m, pvc, {'Vdc', 'Vpv', 'Ipv'}, ' (PV)');
connectGoto(m, pvc, 2, 'pv_meas', [15 25]);
pp = get_param(pvc, 'PortHandles'); add_line(m, pp.Outport(1), pb.Inport(2));

%% ---------------- inverter PWM above the DC link, vabc_ref around the left ----------------
pw = blk('PWM'); pwp = get_param(pw, 'Position');
dpos = get_param(dcs, 'Position');
set_param(pw, 'Position', [pwp(1) dpos(2)-150 pwp(3) dpos(2)-150+(pwp(4)-pwp(2))]);
p2 = portPos(pw, 'Inport', 2);
add_block('simulink/Signal Routing/From', blk('From Vdc (PWM)'), 'GotoTag', 'Vdc', 'ShowName', 'off', ...
    'Position', [p2(1)-70 p2(2)-10 p2(1)-25 p2(2)+10]);
fp = get_param(blk('From Vdc (PWM)'), 'PortHandles'); pwh = get_param(pw, 'PortHandles');
add_line(m, fp.Outport(1), pwh.Inport(2));
gi = get_param(blk('Gate Interface'), 'PortHandles');
add_line(m, pwh.Outport(1), gi.Inport(1), 'autorouting', 'smart');
ch = get_param(blk('Controller'), 'PortHandles');
co = get_param(ch.Outport(1), 'Position'); p1 = portPos(pw, 'Inport', 1);
fr = find_system(m, 'SearchDepth', 1, 'BlockType', 'From');
xl = min(cellfun(@(b) getfield(get_param(b, 'Position'), {1}), fr)) - 30; %#ok<GFLD>
yt = p1(2) - 50;
l = add_line(m, ch.Outport(1), pwh.Inport(1));
set_param(l, 'Points', [co; xl co(2); xl yt; p1(1)-20 yt; p1(1)-20 p1(2); p1]);

%% ---------------- Controller: PV power in the Vdc feedforward ----------------
ctrl = blk('Controller');
modVdc([ctrl '/Vdc control'], LIB);
set_param([ctrl '/dc_meas'], 'PortDimensions', '5');
set_param([ctrl '/Vdc control/dc_meas'], 'PortDimensions', '5');
set_param([dc '/pv_meas'], 'PortDimensions', '2');
set_param([dc '/P, Q grid'], 'PortDimensions', '2');
setSize([dc '/Battery share'], 'P_bat', '1');
setSize([pvc '/MPPT'], 'V_ref', '1');
setSize([pvc '/Duty'], 'd', '1');
set_param(blk('From pv_meas (DC-DC)'), 'GotoTag', 'pv_meas');   % refresh: its Goto was created after it
set_param(blk('From PQ_meas (DC-DC)'), 'GotoTag', 'PQ_meas');

%% ---------------- Notes ----------------
for h = find_system(m, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation')'
    delete(get_param(h, 'Object'));
end
pwp = get_param(pw, 'Position'); fr1 = get_param(blk('From Vdc (DC-DC)'), 'Position');
gr = get_param(blk('Ground'), 'Position'); gn = portPos(blk('Programmable Grid'), 'LConn', 1);
xr = getfield(portPos(blk('PCC V-I'), 'RConn', 1), {1}); %#ok<GFLD>
y3 = getfield(portPos(ctrl, 'Inport', 3), {2}); %#ok<GFLD>
note(m, [fr1(1) pwp(2)-130], sprintf(['Step 4b - PV array (5 kWp) with a boost converter and MPPT on the DC link of step 4a\n' ...
    'DC link: battery (150 cells, DC-DC) and PV string (720 cells, boost) on the same 750 V link.\n' ...
    'PV control: MPPT (perturb and observe) -> PV voltage loop -> PV current loop -> PWM.\n' ...
    'DC-DC control: P_bat* = P* - P_pv (+ a slow loss correction on the measured grid power), so the battery covers\n' ...
    'the PV changes and the grid power stays at the EMS value.\n' ...
    'Controller: Vdc control as in 4a, the feedforward is now battery + PV power.']));
note(m, [gr(3)+130 gn(2)+25], sprintf('Every Simscape network needs\none Solver Configuration (f(x)=0)'));
note(m, [xr+110 y3-35], sprintf(['EMS -> SOC limits -> Q comp.: P* is the grid power\n' ...
    '(the DC-DC subtracts the PV power), Q* goes to the inverter.']));

set_param(m, 'ZoomFactor', 'FitSystem');
save_system(m, f);
fprintf('Saved %s\n', f);
end

%% ======================= subsystems =======================
function addPV(s, LIB)
% Second converter on the same rails, to the right of the battery branch:
% gates PV -> half bridge; midpoint ~ -> L_pv -> I_pv sensor -> PV string (+),
% C_pv and V_pv sensor across the string. The rails (+ at y = 110, - at y = 360)
% and the two ports move to the right end.
b = @(n) [s '/' n];
P = @(blk, side, k) portPos(b(blk), side, k);
yp = 110; yn = 360; dx = 1000;
set_param(b('+'), 'Position', [1880 103 1910 117]);
set_param(b('-'), 'Position', [1880 353 1910 367]);

add_block('simulink/Sources/In1', b('gates PV'), 'Port', '2', 'Position', [20+dx 183 50+dx 197]);
add_block(LIB.s2ps, b('gates PV S-PS'), 'Position', [90+dx 180 120+dx 200], 'FilteringAndDerivatives', 'zero');
add_block(LIB.hb, b('PV half bridge'), 'Position', [170+dx 170 238+dx 238], ...
    'device_type', 'ee.enum.converters.switches.igbt', 'igbt_Vth', '0.5', ...
    'igbt_Ron', 'Ron_sw', 'igbt_Vf', 'Vf_sw', 'diode_param', 'ee.enum.include.yes', ...
    'diode_ModelType', 'ee.enum.converters.diodeModelType.pwl', 'diode_Ron', 'Ron_sw', 'diode_Vf', 'Vf_sw');
add_block(LIB.L, b('L_pv'), 'Position', [290+dx 190 330+dx 220], 'l', 'L_pv', 'r', 'R_pv', 'i_L_specify', 'on', 'i_L', '0');
% + on the PV side: current from the string into the converter is positive
add_block(LIB.cs, b('I_pv sensor'), 'Position', [370+dx 185 410+dx 225], 'Orientation', 'left');
add_block(LIB.C, b('C_pv'), 'Orientation', 'down', 'Position', [460+dx 262 490+dx 302], ...
    'c', 'C_pv', 'vc_specify', 'on', 'vc', 'V_pv0');
add_block(LIB.vs, b('V_pv sensor'), 'Position', [530+dx 260 570+dx 320]);
% PV string on its side: irradiance G and + on the left (G above), - on the right
add_block(LIB.pv, b('PV string'), 'Orientation', 'right', 'BlockMirror', 'off', ...
    'Position', [650+dx 265 710+dx 315], 'Isc', 'Isc_pv', 'Voc', 'Voc_cell', 'N_series', 'Ns_pv');
add_block('simulink/Sources/From Workspace', b('Irradiance profile'), 'VariableName', '[t_G.'' G_G.'']', ...
    'SampleTime', 'Ts', 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value', ...
    'Position', [480+dx 135 550+dx 165]);
add_block(LIB.s2ps, b('G S-PS'), 'Position', [570+dx 140 600+dx 160]);
add_block(LIB.ps2s, b('Ipv PS-S'), 'Position', [440+dx 30 470+dx 50]);
add_block(LIB.ps2s, b('Vpv PS-S'), 'Position', [600+dx 400 630+dx 420]);
add_block('simulink/Sinks/Out1', b('V_pv'), 'Port', '5', 'Position', [1960 403 1990 417]);
add_block('simulink/Sinks/Out1', b('I_pv'), 'Port', '6', 'Position', [1960 33 1990 47]);

ym = getfield(P('PV half bridge', 'RConn', 1), {2}); %#ok<GFLD>
alignPort(b('gates PV S-PS'), 'RConn', 1, P('PV half bridge', 'LConn', 1));
alignPort(b('gates PV'), 'Outport', 1, P('gates PV S-PS', 'Inport', 1));
alignPort(b('L_pv'), 'LConn', 1, [0 ym]);
alignPort(b('I_pv sensor'), 'RConn', 2, [0 ym]);

add_line(s, 'gates PV/1', 'gates PV S-PS/1');
add_line(s, [P('gates PV S-PS', 'RConn', 1); P('PV half bridge', 'LConn', 1)]);
add_line(s, [P('PV half bridge', 'RConn', 1); P('L_pv', 'LConn', 1)]);
add_line(s, [P('L_pv', 'RConn', 1); P('I_pv sensor', 'RConn', 2)]);
io = P('I_pv sensor', 'LConn', 1); pv = P('PV string', 'LConn', 2); gi = P('PV string', 'LConn', 1);
xr = pv(1) - 35;                                         % the PV rail drops to + left of the G input
add_line(s, [io; xr io(2); xr pv(2); pv]);               % PV rail to the string + ...
for x = {P('C_pv', 'LConn', 1), P('V_pv sensor', 'LConn', 1)}
    add_line(s, [x{1}(1) io(2); x{1}]);                  % ... with branches to C_pv and the sensor
end
hp = P('PV half bridge', 'LConn', 3); add_line(s, [hp(1) yp; hp]);   % half bridge + to the + rail
hm = P('PV half bridge', 'RConn', 2); add_line(s, [hm; hm(1) yn]);
for x = {P('C_pv', 'RConn', 1), P('V_pv sensor', 'RConn', 2)}
    add_line(s, [x{1}; x{1}(1) yn]);
end
pm = P('PV string', 'RConn', 1); add_line(s, [pm; pm(1)+20 pm(2); pm(1)+20 yn]);
% irradiance: From Workspace -> S-PS -> G input of the string (between the rail and the string)
add_line(s, 'Irradiance profile/1', 'G S-PS/1');
gs = P('G S-PS', 'RConn', 1);
add_line(s, [gs; gi(1)-15 gs(2); gi(1)-15 gi(2); gi]);
% half bridge names beside the block: below it the - connection would run through the text
for h = {'PV half bridge'}                 % the battery half bridge got the same in step 4a
    hb = get_param(b(h{1}), 'Position'); set_param(b(h{1}), 'ShowName', 'off');
    a = Simulink.Annotation(s, h{1}); a.Position = [hb(3)+6 hb(4)-2 hb(3)+16 hb(4)+8]; a.HorizontalAlignment = 'left';
end
% signals
ps = get_param(b('I_pv sensor'), 'PortHandles'); pp = get_param(b('Ipv PS-S'), 'PortHandles');
add_line(s, ps.RConn(1), pp.LConn(1), 'autorouting', 'smart');
add_line(s, 'Ipv PS-S/1', 'I_pv/1', 'autorouting', 'smart');
vv = P('V_pv sensor', 'RConn', 1); vp = P('Vpv PS-S', 'LConn', 1);
add_line(s, [vv; vv(1) vp(2); vp]);
add_line(s, 'Vpv PS-S/1', 'V_pv/1', 'autorouting', 'smart');

set_param(s, 'ContentPreviewEnabled', 'off', 'MaskDisplay', sprintf(['port_label(''input'',1,''gates bat'');port_label(''input'',2,''gates PV'');' ...
    'port_label(''output'',1,''Vdc'');port_label(''output'',2,''SOC'');port_label(''output'',3,''V_bat'');' ...
    'port_label(''output'',4,''I_bat'');port_label(''output'',5,''V_pv'');port_label(''output'',6,''I_pv'');' ...
    'port_label(''rconn'',1,''+'');port_label(''rconn'',2,''-'');']));
set_param([s '/gates'], 'Name', 'gates bat');
end

function modDCDC(s, LIB)
% The EMS P* is the grid power now: P_bat* = P* - bal_on*V_pv*I_pv.
% dc_meas also carries the PV measurements to the Vdc control: [Vdc V_bat I_bat V_pv I_pv].
b = @(n) [s '/' n];
add_block('simulink/Sources/In1', b('pv_meas'), 'Port', '5', 'Position', [20 283 50 297]);
add_block('simulink/Sources/In1', b('P, Q grid'), 'Port', '6', 'Position', [20 323 50 337]);
lh = get_param(b('Q* (inverter)'), 'LineHandles'); delete_line(lh.Inport(1));
set_param(b('Q* (inverter)'), 'Position', [125 230 140 245], 'ShowName', 'off');
add_line(s, 'split P, Q/2', 'Q* (inverter)/1');
lh = get_param(b('Current reference'), 'LineHandles'); delete_line(lh.Inport(1));
lh = get_param(b('dc_meas'), 'LineHandles'); delete_line(lh.Inport(1));
add_block(LIB.mf, b('Battery share'), 'Position', [190 165 290 215]);
setScript(b('Battery share'), strjoin({
    'function P_bat = fcn(P_ref, pv_meas, PQ, bal_on, Ki_ems, P_corr_max, Tc)'
    '% EMS P* = grid power. The battery delivers what the PV does not:'
    '% P_bat* = P* - P_pv + P_loss   (bal_on = 1);   P_bat* = P*   (bal_on = 0)'
    '% P_loss: a slow integrator on P* - P_grid (measured by the inverter control)'
    '% covers the converter losses, which P* - P_pv alone leaves to the grid.'
    'persistent x'
    'if isempty(x), x = 0; end'
    'P_bat = P_ref - bal_on*pv_meas(1)*pv_meas(2) + x;'
    'x = min(max(x + bal_on*Ki_ems*Tc*(P_ref - PQ(1)), -P_corr_max), P_corr_max);'}, newline), ...
    {'bal_on', 'Ki_ems', 'P_corr_max', 'Tc'});
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b('Battery share'));
ch.ChartUpdate = 'DISCRETE'; ch.SampleTime = 'Tc';   % the integrator steps by Tc (P* comes in at Ts)
add_block('simulink/Signal Routing/Mux', b('Mux dc_meas'), 'Inputs', '2', 'Position', [390 -30 395 10]);
set_param(b('dc_meas'), 'Position', [430 -17 460 -3]);
add_line(s, 'split P, Q/1', 'Battery share/1', 'autorouting', 'smart');
o = portPos(b('Battery share'), 'Outport', 1); i = portPos(b('Current reference'), 'Inport', 1);
l = add_line(s, 'Battery share/1', 'Current reference/1'); set_param(l, 'Points', [o; 320 o(2); 320 i(2); i]);
o = portPos(b('ADC'), 'Outport', 1); i = portPos(b('Mux dc_meas'), 'Inport', 1);
l = add_line(s, 'ADC/1', 'Mux dc_meas/1'); set_param(l, 'Points', [o; 280 o(2); 280 i(2); i]);
add_line(s, 'Mux dc_meas/1', 'dc_meas/1');
% pv_meas and P, Q grid rise to Battery share on two separate verticals
bs = get_param(b('Battery share'), 'Position');
for k = 1:2
    src = {'pv_meas', 'P, Q grid'}; xv = bs(1) - [45 25];
    o = portPos(b(src{k}), 'Outport', 1); i = portPos(b('Battery share'), 'Inport', k + 1);
    l = add_line(s, [src{k} '/1'], sprintf('Battery share/%d', k + 1));
    set_param(l, 'Points', [o; xv(k) o(2); xv(k) i(2); i]);
end
% pv_meas to the dc_meas mux through a local tag (no long line across the subsystem)
o = portPos(b('pv_meas'), 'Outport', 1); i = portPos(b('Mux dc_meas'), 'Inport', 2);
add_block('simulink/Signal Routing/Goto', b('Goto pvm'), 'GotoTag', 'pvm', 'TagVisibility', 'local', ...
    'ShowName', 'off', 'Position', [o(1)+30 o(2)+16 o(1)+80 o(2)+34]);
add_block('simulink/Signal Routing/From', b('From pvm'), 'GotoTag', 'pvm', ...
    'ShowName', 'off', 'Position', [i(1)-65 i(2)-9 i(1)-20 i(2)+9]);
l = add_line(s, 'pv_meas/1', 'Goto pvm/1');
set_param(l, 'Points', [o; o(1)+15 o(2); o(1)+15 o(2)+25; o(1)+30 o(2)+25]);
add_line(s, 'From pvm/1', 'Mux dc_meas/2');
l = get_param(b('Battery share'), 'LineHandles'); logAs(l.Outport(1), 'P_bat_ref');
set_param(s, 'MaskDisplay', sprintf(['port_label(''input'',1,''Vdc'');port_label(''input'',2,''V_bat'');port_label(''input'',3,''I_bat'');' ...
    'port_label(''input'',4,''P*,Q*'');port_label(''input'',5,''pv meas'');port_label(''input'',6,''P,Q grid'');port_label(''output'',1,''gates'');port_label(''output'',2,''dc meas'');']));
end

function buildPVctrl(s, m, LIB)
% [Vdc, V_pv, I_pv] -> period average -> ADC (Tc) -> local tags vdc / vpv / ipv
% MPPT -> V_pv loop -> i_pv loop -> duty -> compute delay -> carrier PWM -> gates [upper; lower]
% The main path runs along one line (y0); the measurements come in through local From blocks.
delete_line(s, 'In1/1', 'Out1/1');
b = @(n) [s '/' n];
y0 = 118;
set_param(b('In1'), 'Name', 'Vdc', 'Position', [20 43 50 57]);
add_block('simulink/Sources/In1', b('V_pv'), 'Port', '2', 'Position', [20 83 50 97]);
add_block('simulink/Sources/In1', b('I_pv'), 'Port', '3', 'Position', [20 123 50 137]);
set_param(b('Out1'), 'Name', 'gates', 'Position', [1890 y0+16 1920 y0+30]);
add_block('simulink/Sinks/Out1', b('pv_meas'), 'Port', '2', 'Position', [1890 293 1920 307]);

% measurements -> local tags
add_block('simulink/Signal Routing/Mux', b('Mux meas'), 'Inputs', '3', 'Position', [90 35 95 145]);
add_block('simulink/Discrete/Discrete FIR Filter', b('Period avg'), 'Coefficients', 'b_avg', ...
    'SampleTime', 'Ts', 'Position', [130 75 190 105]);
add_block('simulink/Signal Attributes/Rate Transition', b('ADC'), 'OutPortSampleTime', 'Tc', ...
    'Position', [220 75 260 105]);
add_block('simulink/Signal Routing/Demux', b('Vdc, V_pv, I_pv'), 'Outputs', '3', 'Position', [300 35 305 145]);
tags = {'vdc', 'vpv', 'ipv'};
for k = 1:3
    p = portPos(b('Vdc, V_pv, I_pv'), 'Outport', k);
    add_block('simulink/Signal Routing/Goto', b(['Goto ' tags{k}]), 'GotoTag', tags{k}, 'ShowName', 'off', ...
        'TagVisibility', 'local', 'Position', [p(1)+30 p(2)-9 p(1)+75 p(2)+9]);
end

% MPPT (below the main path) -> PV voltage loop (V_pv above V_pv* -> draw more current)
add_block(LIB.mf, b('MPPT'), 'Position', [470 160 580 220]);
setScript(b('MPPT'), strjoin({
    'function V_ref = fcn(V_pv, I_pv, N_mppt, dV_mppt, V_mppt0, Voc_pv, C_pv, Tc)'
    '% Perturb and observe with irradiance-trend removal (dP-P&O, Sera et al.).'
    '% Every N_mppt controller periods V_pv* moves by dV_mppt. The string power is'
    '% measured in two windows at the end of each period (A, then B), after V_pv'
    '% has settled. B - A is the change the irradiance alone causes; scaled to a'
    '% whole period and subtracted, what is left is the effect of the step.'
    '% Plain P&O reads a rising irradiance as "the step helped" and walks away'
    '% from the MPP.'
    '% I_pv is the inductor current: the string power adds back the energy that'
    '% C_pv takes or gives while V_pv moves (C_pv/2 * d(V^2)/dt).'
    'persistent Vr dir k acc V0 PA Pold'
    'if isempty(Vr), Vr = V_mppt0; dir = -1; k = 0; acc = 0; V0 = V_pv; PA = 0; Pold = 0; end'
    'n = floor(N_mppt/4);                        % samples per window'
    'k = k + 1;'
    'if k > N_mppt - 2*n, acc = acc + V_pv*I_pv; end'
    'if k == N_mppt - 2*n, acc = 0; V0 = V_pv; end'
    'if k == N_mppt - n                          % end of window A'
    '    PA = acc/n + C_pv/2*(V_pv^2 - V0^2)/(n*Tc);  acc = 0;  V0 = V_pv;'
    'end'
    'if k >= N_mppt                              % end of window B: decide'
    '    PB = acc/n + C_pv/2*(V_pv^2 - V0^2)/(n*Tc);'
    '    trend = (PB - PA)*N_mppt/n;             % irradiance change over one period'
    '    if PB - Pold - trend < 0, dir = -dir; end'
    '    Pold = PB;  acc = 0;  k = 0;'
    '    Vr = min(max(Vr + dir*dV_mppt, 0.5*Voc_pv), Voc_pv);'
    'end'
    'V_ref = Vr;'}, newline), {'N_mppt', 'dV_mppt', 'V_mppt0', 'Voc_pv', 'C_pv', 'Tc'});
add_block('simulink/Math Operations/Sum', b('error V'), 'Inputs', '+-', 'IconShape', 'rectangular', ...
    'Position', [640 y0-12 660 y0+38]);
add_block('simulink/Sources/Step', b('run'), 'Time', 't_en', 'SampleTime', 'Tc', 'Position', [690 170 720 200]);
add_block('simulink/Math Operations/Product', b('hold until t_en'), 'Position', [750 y0-12 780 y0+38]);
add_block(LIB.pid, b('PI V_pv'), 'Position', [820 y0-17 900 y0+43], ...
    'Controller', 'PI', 'P', 'Kp_pvv', 'I', 'Ki_pvv', 'SampleTime', 'Tc', 'IntegratorMethod', 'Forward Euler', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'I_pv_max', 'LowerSaturationLimit', '0', ...
    'AntiWindupMode', 'clamping');
% PV current loop and duty (same design as the battery converter)
add_block('simulink/Math Operations/Sum', b('error i'), 'Inputs', '+-', 'IconShape', 'rectangular', ...
    'Position', [950 y0 970 y0+50]);
add_block(LIB.pid, b('PI i_pv'), 'Position', [1010 y0-5 1090 y0+55], ...
    'Controller', 'PI', 'P', 'Kp_pv', 'I', 'Ki_pv', 'SampleTime', 'Tc', 'IntegratorMethod', 'Forward Euler', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'Vdc_ref/2', 'LowerSaturationLimit', '-Vdc_ref/2', ...
    'AntiWindupMode', 'clamping');
add_block(LIB.mf, b('Duty'), 'Position', [1170 y0+13 1270 y0+83]);
setScript(b('Duty'), strjoin({
    'function d = fcn(v_L, V_pv, Vdc)'
    '% L_pv di_pv/dt = V_pv - d*Vdc: the PI gives the inductor voltage v_L,'
    '% V_pv is fed forward and the division by Vdc removes the DC-link voltage.'
    'd = (V_pv - v_L)/max(Vdc, 1);'
    'd = min(max(d, 0), 1);'}, newline), {});
add_block('simulink/Discrete/Unit Delay', b('Compute delay'), 'SampleTime', 'Tc', ...
    'InitialCondition', 'V_pv0/Vdc_ref', 'Position', [1310 y0+33 1350 y0+63]);
add_block('simulink/Signal Attributes/Rate Transition', b('DAC'), 'OutPortSampleTime', 'Ts', ...
    'Deterministic', 'off', 'Position', [1380 y0+33 1420 y0+63]);
add_block('simulink/Math Operations/Gain', b('x2'), 'Gain', '2', 'Position', [1450 y0+33 1480 y0+63]);
add_block('simulink/Math Operations/Bias', b('-1'), 'Bias', '-1', 'Position', [1500 y0+33 1530 y0+63]);
add_block([m '/PWM/carrier'], b('carrier'), 'Position', [1500 y0+95 1540 y0+125]);
add_block('simulink/Logic and Bit Operations/Relational Operator', b('m > carrier'), 'Operator', '>', ...
    'OutDataTypeStr', 'boolean', 'Position', [1570 y0+29 1600 y0+104]);
add_block('simulink/Logic and Bit Operations/Logical Operator', b('lower'), 'Operator', 'NOT', ...
    'Position', [1630 y0+75 1660 y0+105]);
add_block('simulink/Signal Routing/Mux', b('Mux gates'), 'Inputs', '2', 'Position', [1690 y0+25 1695 y0+115]);
add_block('simulink/Sources/Step', b('enable'), 'Time', 't_en', 'SampleTime', 'Ts', 'Position', [1690 y0+135 1730 y0+165]);
add_block('simulink/Logic and Bit Operations/Logical Operator', b('AND'), 'Operator', 'AND', ...
    'Position', [1750 y0+25 1780 y0+75]);
add_block('simulink/Signal Attributes/Data Type Conversion', b('to double'), 'OutDataTypeStr', 'double', ...
    'Position', [1810 y0+13 1850 y0+33]);
add_block('simulink/Signal Routing/Mux', b('Mux pv_meas'), 'Inputs', '2', 'Position', [1830 280 1835 320]);

c = {'Vdc/1', 'Mux meas/1'; 'V_pv/1', 'Mux meas/2'; 'I_pv/1', 'Mux meas/3'
     'Mux meas/1', 'Period avg/1'; 'Period avg/1', 'ADC/1'; 'ADC/1', 'Vdc, V_pv, I_pv/1'
     'Vdc, V_pv, I_pv/1', 'Goto vdc/1'; 'Vdc, V_pv, I_pv/2', 'Goto vpv/1'; 'Vdc, V_pv, I_pv/3', 'Goto ipv/1'
     'MPPT/1', 'error V/2'; 'error V/1', 'hold until t_en/1'; 'run/1', 'hold until t_en/2'
     'hold until t_en/1', 'PI V_pv/1'; 'PI V_pv/1', 'error i/1'; 'error i/1', 'PI i_pv/1'
     'PI i_pv/1', 'Duty/1'; 'Duty/1', 'Compute delay/1'; 'Compute delay/1', 'DAC/1'; 'DAC/1', 'x2/1'; 'x2/1', '-1/1'
     '-1/1', 'm > carrier/1'; 'carrier/1', 'm > carrier/2'; 'm > carrier/1', 'Mux gates/1'
     'm > carrier/1', 'lower/1'; 'lower/1', 'Mux gates/2'
     'Mux gates/1', 'AND/1'; 'enable/1', 'AND/2'; 'AND/1', 'to double/1'; 'to double/1', 'gates/1'
     'Mux pv_meas/1', 'pv_meas/1'};
for k = 1:size(c, 1)
    add_line(s, c{k, 1}, c{k, 2}, 'autorouting', 'smart');
end
% measurements where they are used
localFrom(s, 'vpv', 'MPPT', 1); localFrom(s, 'ipv', 'MPPT', 2);
localFrom(s, 'vpv', 'error V', 1); localFrom(s, 'ipv', 'error i', 2);
localFrom(s, 'vpv', 'Duty', 2); localFrom(s, 'vdc', 'Duty', 3);
localFrom(s, 'vpv', 'Mux pv_meas', 1); localFrom(s, 'ipv', 'Mux pv_meas', 2);
l = get_param(b('MPPT'), 'LineHandles'); logAs(l.Outport(1), 'V_pv_ref');
l = get_param(b('PI V_pv'), 'LineHandles'); logAs(l.Outport(1), 'i_pv_ref');
set_param(s, 'ContentPreviewEnabled', 'off', 'MaskDisplay', sprintf(['port_label(''input'',1,''Vdc'');port_label(''input'',2,''V_pv'');port_label(''input'',3,''I_pv'');' ...
    'port_label(''output'',1,''gates'');port_label(''output'',2,''pv meas'');']));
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

function modVdc(s, LIB)
% Feedforward: battery power + PV power (both measured on the DC side).
% The demux grows downwards (outputs 40 apart), V_pv*I_pv sits under V_bat*I_bat.
b = @(n) [s '/' n];
dm = b('Vdc, V_bat, I_bat');
set_param(dm, 'Outputs', '5', 'Position', [90 80 95 280]);
set_param(dm, 'Name', 'Vdc, V_bat, I_bat, V_pv, I_pv');
dm = b('Vdc, V_bat, I_bat, V_pv, I_pv');
set_param(b('P_bat* (DC-DC)'), 'Name', 'P* (DC-DC)');
an = find_system(s, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'annotation');
for h = an(:)'
    o = get_param(h, 'Object');
    if startsWith(o.Text, 'P_bat*'), o.Text = 'P*: used by the DC-DC control (battery share)'; end
end
% the demux grew: re-draw its lines and the feedforward path
lh = get_param(dm, 'LineHandles'); delete_line(lh.Outport(lh.Outport > 0));
lh = get_param(b('ff_on'), 'LineHandles'); delete_line(lh.Inport(1));
lh = get_param(b('dc_meas'), 'LineHandles'); delete_line(lh.Outport(1));
add_block('simulink/Math Operations/Product', b('V_pv*I_pv'), 'Position', [300 205 330 275]);
add_block('simulink/Math Operations/Sum', b('P_dc'), 'Inputs', '++', 'IconShape', 'rectangular', ...
    'Position', [380 145 400 255]);
set_param(b('ff_on'), 'Position', [450 185 510 215]);
c = {'dc_meas/1', [get_param(dm, 'Name') '/1']
     [get_param(dm, 'Name') '/1'], 'Energy error/2'
     [get_param(dm, 'Name') '/2'], 'V_bat*I_bat/1'; [get_param(dm, 'Name') '/3'], 'V_bat*I_bat/2'
     [get_param(dm, 'Name') '/4'], 'V_pv*I_pv/1'; [get_param(dm, 'Name') '/5'], 'V_pv*I_pv/2'
     'V_bat*I_bat/1', 'P_dc/1'; 'V_pv*I_pv/1', 'P_dc/2'; 'P_dc/1', 'ff_on/1'};
for k = 1:size(c, 1)
    add_line(s, c{k, 1}, c{k, 2}, 'autorouting', 'smart');
end
lh = get_param(b('ff_on'), 'LineHandles'); delete_line(lh.Outport(1));
add_line(s, 'ff_on/1', 'P*/2', 'autorouting', 'smart');
set_param(b('P_bat*, Q*'), 'Name', 'P*, Q* (EMS)');
set_param(s, 'MaskDisplay', sprintf([ ...
    'port_label(''input'',1,''P*,Q* EMS'');port_label(''input'',2,''dc meas'');port_label(''output'',1,''P*,Q* inv'');']));
end

%% ======================= helpers =======================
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
