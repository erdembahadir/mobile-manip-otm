function build_k0_test(dirOut)
%BUILD_K0_TEST  Generate controllers/k0_test.slx, the reference controller (also the template for K1..K5):
%       v = vF,  omega = 0,  qd = Kp * (q_ready - q)          (the arm just holds its ready pose)
%   FIXED PORTS: Inport "state" (Bus: MotmState), Outport "cmd" (Bus: MotmCmd). Parameters Kp, q_ready live in the model workspace.
    if nargin < 1, dirOut = fullfile(fileparts(mfilename('fullpath')), 'controllers'); end
    if ~exist(dirOut, 'dir'), mkdir(dirOut); end
    motm_buses();
    name = 'k0_test';
    if bdIsLoaded(name), close_system(name, 0); end
    new_system(name); load_system(name);
    set_param(name, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.02', 'StopTime', '10', ...
        'InitFcn', 'motm_buses', 'PreLoadFcn', 'motm_buses', 'SignalLogging', 'off');
    mws = get_param(name, 'ModelWorkspace');
    assignin(mws, 'Kp', 2.0);                          % [1/s]
    assignin(mws, 'q_ready', motm_ready_pose());       % rad, from platform_params.yaml (arm_ready_pose)

    add_block('simulink/Sources/In1', [name '/state'], 'OutDataTypeStr', 'Bus: MotmState', 'Position', [30 140 60 154]);
    add_block('simulink/Signal Routing/Bus Selector', [name '/sel'], 'OutputSignals', 'vF,q1,q2,q3,q4,q5,q6', 'Position', [110 80 115 240]);
    add_block('simulink/Signal Routing/Mux', [name '/q'], 'Inputs', '6', 'Position', [190 150 195 250]);
    add_block('simulink/Sources/Constant', [name '/q_ready'], 'Value', 'q_ready', 'Position', [190 270 250 290]);
    add_block('simulink/Math Operations/Sum', [name '/err'], 'Inputs', '+-', 'Position', [290 190 320 260]);
    add_block('simulink/Math Operations/Gain', [name '/Kp'], 'Gain', 'Kp', 'Position', [350 210 400 240]);
    add_block('simulink/Signal Routing/Demux', [name '/qd'], 'Outputs', '6', 'Position', [440 150 445 260]);
    add_block('simulink/Signal Attributes/Signal Conversion', [name '/v_cmd'], 'Position', [440 60 470 80]);   % v = vF (a no-op that lets the line be named "v")
    add_block('simulink/Sources/Constant', [name '/omega0'], 'Value', '0', 'Position', [440 90 480 110]);
    add_block('simulink/Signal Routing/Bus Creator', [name '/cmd_bus'], 'Inputs', '8', 'UseBusObject', 'on', 'BusObject', 'MotmCmd', ...
        'NonVirtualBus', 'on', 'Position', [540 80 545 270]);
    add_block('simulink/Sinks/Out1', [name '/cmd'], 'OutDataTypeStr', 'Bus: MotmCmd', 'Position', [620 170 650 184]);

    add_line(name, 'state/1', 'sel/1');
    for i = 1:6, add_line(name, sprintf('sel/%d', i + 1), sprintf('q/%d', i)); end
    add_line(name, 'q/1', 'err/2');                       % err = q_ready - q  (input 1 = +, input 2 = -)
    add_line(name, 'q_ready/1', 'err/1');
    add_line(name, 'err/1', 'Kp/1');
    add_line(name, 'Kp/1', 'qd/1');
    names = {'v', 'omega', 'qd1', 'qd2', 'qd3', 'qd4', 'qd5', 'qd6'};
    add_line(name, 'sel/1', 'v_cmd/1'); h = add_line(name, 'v_cmd/1', 'cmd_bus/1'); set_param(h, 'Name', names{1});
    h = add_line(name, 'omega0/1', 'cmd_bus/2'); set_param(h, 'Name', names{2});
    for i = 1:6, h = add_line(name, sprintf('qd/%d', i), sprintf('cmd_bus/%d', i + 2)); set_param(h, 'Name', names{i + 2}); end
    add_line(name, 'cmd_bus/1', 'cmd/1');
    save_system(name, fullfile(dirOut, [name '.slx']));
    close_system(name, 0);
end
