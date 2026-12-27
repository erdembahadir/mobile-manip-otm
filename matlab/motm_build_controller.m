function motm_build_controller(name, className, paramFn, dirOut)
%MOTM_BUILD_CONTROLLER  Generate controllers/<name>.slx for a MATLAB-System-block controller (class derived from motm.ctrl.Base):
%       Inport state (Bus: MotmState) -> Bus Selector -> Mux[31] -> MATLAB System block <className> -> Demux[8] -> Bus Creator (MotmCmd) -> Outport cmd
%   FIXED PORTS exactly like k0_test. The parameters come from <paramFn>.m (function returning a struct), not from the model.
    here = fileparts(mfilename('fullpath'));
    if nargin < 4, dirOut = fullfile(here, 'controllers'); end
    motm_paths(); motm_buses();
    L = motm_interface_layout();
    if bdIsLoaded(name), close_system(name, 0); end
    new_system(name); load_system(name);
    set_param(name, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.02', 'StopTime', '10', ...
        'InitFcn', 'motm_buses', 'PreLoadFcn', 'motm_buses');
    add_block('simulink/Sources/In1', [name '/state'], 'OutDataTypeStr', 'Bus: MotmState', 'Position', [30 300 60 314]);
    add_block('simulink/Signal Routing/Bus Selector', [name '/sel'], 'OutputSignals', strjoin(L.state.names, ','), 'Position', [110 30 115 570]);
    add_block('simulink/Signal Routing/Mux', [name '/vec'], 'Inputs', num2str(L.state.n), 'Position', [180 30 185 570]);
    add_block('simulink/User-Defined Functions/MATLAB System', [name '/law'], 'System', className, 'ParamFn', paramFn, 'Position', [260 270 400 340]);
    add_block('simulink/Signal Routing/Demux', [name '/out'], 'Outputs', '8', 'Position', [470 270 475 340]);
    add_block('simulink/Signal Routing/Bus Creator', [name '/cmd_bus'], 'Inputs', '8', 'UseBusObject', 'on', 'BusObject', 'MotmCmd', ...
        'NonVirtualBus', 'on', 'Position', [540 270 545 340]);
    add_block('simulink/Sinks/Out1', [name '/cmd'], 'OutDataTypeStr', 'Bus: MotmCmd', 'Position', [620 295 650 309]);
    add_line(name, 'state/1', 'sel/1');
    for i = 1:L.state.n, add_line(name, sprintf('sel/%d', i), sprintf('vec/%d', i)); end
    add_line(name, 'vec/1', 'law/1');
    add_line(name, 'law/1', 'out/1');
    names = L.cmd.names(3:end);
    for i = 1:8, h = add_line(name, sprintf('out/%d', i), sprintf('cmd_bus/%d', i)); set_param(h, 'Name', names{i}); end
    add_line(name, 'cmd_bus/1', 'cmd/1');
    save_system(name, fullfile(dirOut, [name '.slx']));
    close_system(name, 0);
end
