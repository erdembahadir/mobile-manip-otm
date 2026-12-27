function motm_build_staged(name, className, paramFn, lawTitle, lawNote, lawFormula, dirOut)
%MOTM_BUILD_STAGED  controllers/<name>.slx with a READABLE top level (same ports as k0_test: Inport state (MotmState) -> Outport cmd (MotmCmd)):
%     state -> [0 State bus -> vector] -> [1 Kinematics (FK, Jacobian)] -> [2 Reference / Error] -> [3 Control law (K-specific)]
%           -> [4 Saturation / Clamps] -> [5 Cmd (bus)] -> cmd
%   Each subsystem holds one MATLAB System block (class className, Stage = kine|ref|law|clamp) that calls the same MATLAB code as the monolithic
%   block; only the law differs between K1..K5. (Kinematics comes first because the reference/descent logic needs the TCP position.)
    here = fileparts(mfilename('fullpath'));
    if nargin < 7, dirOut = fullfile(here, 'controllers'); end
    motm_paths(); motm_buses();
    L = motm_interface_layout();
    if bdIsLoaded(name), close_system(name, 0); end
    new_system(name); load_system(name);
    set_param(name, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.02', 'StopTime', '10', ...
        'InitFcn', 'motm_buses', 'PreLoadFcn', 'motm_buses');
    add_block('simulink/Sources/In1', [name '/state'], 'OutDataTypeStr', 'Bus: MotmState', 'Position', [30 250 60 264]);
    add_block('simulink/Sinks/Out1', [name '/cmd'], 'OutDataTypeStr', 'Bus: MotmCmd', 'Position', [2100 250 2130 264]);

    % ---- 0 state unpack ----
    s0 = sub(name, '0 State bus to vector', [120 230 260 290]);
    add_block('simulink/Sources/In1', [s0 '/state'], 'OutDataTypeStr', 'Bus: MotmState', 'Position', [30 300 60 314]);
    add_block('simulink/Signal Routing/Bus Selector', [s0 '/sel'], 'OutputSignals', strjoin(L.state.names, ','), 'Position', [110 30 115 570]);
    add_block('simulink/Signal Routing/Mux', [s0 '/vec'], 'Inputs', num2str(L.state.n), 'Position', [180 30 185 570]);
    add_block('simulink/Sinks/Out1', [s0 '/state_vec'], 'Position', [260 295 290 309]);
    add_line(s0, 'state/1', 'sel/1');
    for i = 1:L.state.n, add_line(s0, sprintf('sel/%d', i), sprintf('vec/%d', i)); end
    add_line(s0, 'vec/1', 'state_vec/1');

    % ---- 1 Kinematics ----
    s1 = stageSub(name, '1 Kinematics (FK, Jacobian)', [420 60 610 360], className, paramFn, 'kine', 'Kinematics: rigidBodyTree FK + Jacobian', ...
        {'state_vec'}, {'q', 'J', 'J_base', 'p_tcp_arm', 'R_tcp_arm', 'T_odom_arm', 'tcp_odom'});
    % ---- 2 Reference / Error ----
    s2 = stageSub(name, '2 Reference and error', [820 60 1010 300], className, paramFn, 'ref', 'Target sequence + TCP error (arm frame)', ...
        {'state_vec', 'p_tcp_arm', 'R_tcp_arm', 'T_odom_arm', 'tcp_odom'}, {'e_tcp', 'mode', 'p_target_arm'});
    % ---- 3 Control law ----
    s3 = stageSub(name, ['3 Control law (' lawTitle ')'], [1230 60 1450 380], className, paramFn, 'law', [lawTitle ': ' lawNote], ...
        {'state_vec', 'q', 'J', 'J_base', 'tcp_odom', 'T_odom_arm', 'e_tcp', 'mode'}, {'omega', 'qdot'});
    if nargin >= 6 && ~isempty(lawFormula)          % formula note inside the control-law subsystem (visible in the exported figure)
        a = Simulink.Annotation([s3 '/formula']); a.Text = lawFormula; a.Position = [60 470 700 560]; a.FontSize = 11;
    end
    % ---- 4 Saturation / clamps ----
    s4 = stageSub(name, '4 Saturation and clamps', [1650 60 1810 260], className, paramFn, 'clamp', 'joint-limit stop + joint rate limit (counted)', ...
        {'state_vec', 'q', 'omega', 'qdot'}, {'cmd_vec'});
    % ---- 5 Cmd bus ----
    s5 = sub(name, '5 Cmd (bus MotmCmd)', [1950 230 2020 290]);
    add_block('simulink/Sources/In1', [s5 '/cmd_vec'], 'Position', [30 100 60 114]);
    add_block('simulink/Signal Routing/Demux', [s5 '/out'], 'Outputs', '8', 'Position', [110 40 115 180]);
    add_block('simulink/Signal Routing/Bus Creator', [s5 '/cmd_bus'], 'Inputs', '8', 'UseBusObject', 'on', 'BusObject', 'MotmCmd', ...
        'NonVirtualBus', 'on', 'Position', [200 40 205 180]);
    add_block('simulink/Sinks/Out1', [s5 '/cmd'], 'OutDataTypeStr', 'Bus: MotmCmd', 'Position', [280 105 310 119]);
    add_line(s5, 'cmd_vec/1', 'out/1');
    names = L.cmd.names(3:end);
    for i = 1:8, h = add_line(s5, sprintf('out/%d', i), sprintf('cmd_bus/%d', i)); set_param(h, 'Name', names{i}); end
    add_line(s5, 'cmd_bus/1', 'cmd/1');

    % ---- top-level wiring with labelled signals (fan-out signals use Goto/From tags to keep the diagram readable) ----
    nm0 = get_param(s0, 'Name'); nm1 = get_param(s1, 'Name'); nm2 = get_param(s2, 'Name'); nm3 = get_param(s3, 'Name');
    nm4 = get_param(s4, 'Name'); nm5 = get_param(s5, 'Name');
    for q = {s0, s1, s2, s3, s4, s5}, set_param(q{1}, 'ContentPreviewEnabled', 'off'); end
    ln(name, 'state/1', [nm0 '/1'], 'state (bus)');
    ln(name, [nm0 '/1'], [nm1 '/1'], 'state_vec');
    tagged(name, nm0, 1, {{nm2, 1}, {nm3, 1}, {nm4, 1}}, 'state_vec');
    % kinematics outputs: 1 q, 2 J, 3 J_base, 4 p_tcp_arm, 5 R_tcp_arm, 6 T_odom_arm, 7 tcp_odom
    ln(name, [nm1 '/4'], [nm2 '/2'], 'p_tcp_arm');
    ln(name, [nm1 '/5'], [nm2 '/3'], 'R_tcp_arm');
    tagged(name, nm1, 6, {{nm2, 4}, {nm3, 6}}, 'T_odom_arm');
    tagged(name, nm1, 7, {{nm2, 5}, {nm3, 5}}, 'tcp_odom');
    tagged(name, nm1, 1, {{nm3, 2}, {nm4, 2}}, 'q');
    tagged(name, nm1, 2, {{nm3, 3}}, 'J');
    tagged(name, nm1, 3, {{nm3, 4}}, 'J_base');
    tagged(name, nm2, 1, {{nm3, 7}}, 'e_tcp');
    tagged(name, nm2, 2, {{nm3, 8}}, 'mode');
    ln(name, [nm3 '/1'], [nm4 '/3'], 'omega');
    ln(name, [nm3 '/2'], [nm4 '/4'], 'qdot');
    ln(name, [nm4 '/1'], [nm5 '/1'], 'cmd_vec');
    ln(name, [nm5 '/1'], 'cmd/1', 'cmd (bus)');
    add_block('built-in/Terminator', [name '/term_pt'], 'Position', [820 300 835 315]);
    ln(name, [nm2 '/3'], 'term_pt/1', 'p_target_arm');
    save_system(name, fullfile(dirOut, [name '.slx']));
    close_system(name, 0);
end

function p = sub(parent, nm, pos)
    p = [parent '/' nm];
    add_block('simulink/Ports & Subsystems/Subsystem', p, 'Position', pos);
    Simulink.SubSystem.deleteContents(p);
end

function p = stageSub(parent, nm, pos, className, paramFn, stage, title, ins, outs)
    p = sub(parent, nm, pos);
    n = max(numel(ins), numel(outs)) * 40 + 40;
    blk = [p '/' regexprep(title, '[/\n]', '-')];
    add_block('simulink/User-Defined Functions/MATLAB System', blk, 'System', className, 'ParamFn', paramFn, 'Stage', stage, ...
        'Position', [250 40 470 40 + n]);
    for i = 1:numel(ins)
        add_block('simulink/Sources/In1', [p '/' ins{i}], 'Position', [40 50 + 40*(i-1) 70 64 + 40*(i-1)]);
        add_line(p, [ins{i} '/1'], [get_param(blk, 'Name') sprintf('/%d', i)]);
    end
    for i = 1:numel(outs)
        add_block('simulink/Sinks/Out1', [p '/' outs{i}], 'Position', [650 50 + 40*(i-1) 680 64 + 40*(i-1)]);
        h = add_line(p, [get_param(blk, 'Name') sprintf('/%d', i)], [outs{i} '/1']); set_param(h, 'Name', outs{i});
    end
    p = [parent '/' get_param(p, 'Name')];
end

function tagged(sys, srcName, srcPort, dsts, tag)
%TAGGED  Goto at the source port and a From at every destination port (named tag), instead of long wires
    ph = get_param([sys '/' srcName], 'PortHandles'); pp = get_param(ph.Outport(srcPort), 'Position');
    g = [sys '/G_' srcName '_' tag]; add_block('simulink/Signal Routing/Goto', g, 'GotoTag', tag, 'TagVisibility', 'local', ...
        'Position', [pp(1) + 25, pp(2) - 7, pp(1) + 95, pp(2) + 7], 'ShowName', 'off');
    add_line(sys, [srcName sprintf('/%d', srcPort)], ['G_' srcName '_' tag '/1']);
    for i = 1:numel(dsts)
        d = dsts{i}; dh = get_param([sys '/' d{1}], 'PortHandles'); dp = get_param(dh.Inport(d{2}), 'Position');
        fn = sprintf('F_%s_%s_%d', tag, strrep(d{1}(1:1), ' ', ''), i * 10 + d{2});
        add_block('simulink/Signal Routing/From', [sys '/' fn], 'GotoTag', tag, 'Position', [dp(1) - 100, dp(2) - 7, dp(1) - 30, dp(2) + 7], 'ShowName', 'off');
        add_line(sys, [fn '/1'], [d{1} sprintf('/%d', d{2})]);
    end
end

function ln(sys, a, b, label)
    h = add_line(sys, a, b, 'autorouting', 'smart');
    if ~isempty(label), set_param(h, 'Name', label); end
end
