function build_harness(controller)
%BUILD_HARNESS  Generate matlab/motm_harness.slx (and controllers/k0_test.slx) programmatically. Re-run any time.
%
%   state k (blocking) --> unpack (Demux -> Bus Creator, bus MotmState) --> Model block "controller" --> cmd bus (MotmCmd)
%        |                                                                       |
%        +--> version, k ------------------------------------------------------>  pack [version k v omega qd1..6] --> publish cmd (echo k)
%   done --> Stop Simulation
%
%   * Fixed-step discrete, Ts = 0.02 s = the lockstep control period, normal mode, interpreted MATLAB System blocks for the ROS side
%     (Simulink has no blocking ROS 2 Subscribe block -> motm.StateReceive / motm.CmdSend, see +motm/Link.m).
%   * The controller is a MODEL REFERENCE: its model name is parameter of the harness, set with
%       set_param('motm_harness/controller', 'ModelName', 'my_controller')      (motm_run_episode('my_controller') does this)
%     Every controller has the same ports: Inport state (Bus: MotmState) -> Outport cmd (Bus: MotmCmd).
    here = fileparts(mfilename('fullpath'));
    if nargin < 1, controller = 'k0_test'; end
    motm_paths();
    build_k0_test();
    motm_build_staged('k_ref', 'motm.ctrl.KRef', 'k_ref_params', 'k_ref', 'DLS resolved-rate + base feed-forward', sprintf('qd = J''(JJ''+lam^2 I)^-1 [Kp e_p + v_ff ; Kr e_r + w_ff]   (v_ff, w_ff = measured base motion)\nomega = line following (P on lateral / heading error), v = vF'));      % REFERENCE / TEMPLATE, not one of the compared methods
    motm_build_staged('k1_pid', 'motm.ctrl.K1', 'k1_params', 'K1 decoupled PID', 'base PID + arm Cartesian PID, arm-only DLS', sprintf('base: omega = kh e_h + kd de_h/dt, heading ref from  ky e_y + ki_y int(e_y)\narm: x_d = Kp e_p + Ki int(e_p) + Kd de_p/dt + v_ff ; Kr e_r + w_ff ;  qd = arm-only DLS(J, x_d)'));
    motm_build_staged('k2_pinv', 'motm.ctrl.K2', 'k2_params', 'K2 whole-body pseudo-inverse', 'DLS J+ and null space (joint centering)', sprintf('zeta = [omega; qd] = Jr+ (x_d - Jv vF) + (I - Jr+ Jr) z ,   Jr = [Jw J] (6x7), Jr+ damped\nx_d = [Kp e_p ; Kr e_r],  null space z = [omega_line ; kc (q_ready - q)]  (joint centering)'));
    motm_build_staged('k3_qp', 'motm.ctrl.K3', 'k3_params', 'K3 reactive QP', 'quadprog with slack, velocity dampers', sprintf('min 1/2 zeta''Q zeta + c''zeta ,  c = [-w_om omega_line ; -k_m grad(manipulability) ; 0]\ns.t.  Jr zeta + slack = x_d - Jv vF ,  velocity bounds with dampers near joint limits ;  quadprog'));
    motm_build_staged('k4_mpc', 'motm.ctrl.K4', 'k4_params', 'K4 LTV MPC N=10', 'condensed QP, object const-velocity prediction', sprintf('N = 10 (0.2 s) LTV:  e(j+1) = e(j) + Ts ( x_obj - Jr zeta(j) - Jv vF )\nmin sum e''Qe e + (zeta-zref)''R(zeta-zref) + dzeta''S dzeta ,  bounds with dampers ;  quadprog,  object: const. velocity (LS fit)'));
    motm_build_staged('k5_smc', 'motm.ctrl.K5', 'k5_params', 'K5 sliding mode', 'kinematic SMC, boundary layer, whole-body map', sprintf('sliding surface s = e + lam int(e) ,  x_d = lam_e e + K sat(s/phi)   (boundary layer phi, conditional integration)\nzeta = Jr+ (x_d - Jv vF) + (I - Jr+ Jr) z   (same whole-body map and null space as K2)'));
    motm_buses();
    L = motm_interface_layout();
    name = 'motm_harness';
    if bdIsLoaded(name), close_system(name, 0); end
    new_system(name); load_system(name);
    set_param(name, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '0.02', 'StopTime', '2000', ...
        'InitFcn', 'motm_buses', 'PreLoadFcn', 'motm_buses', 'SimulationMode', 'normal');

    add_block('simulink/User-Defined Functions/MATLAB System', [name '/state_rx'], 'System', 'motm.StateReceive', ...
        'Position', [40 100 140 160]);
    add_block('simulink/Signal Routing/Demux', [name '/unpack'], 'Outputs', num2str(L.state.n), 'DisplayOption', 'bar', ...
        'Position', [200 40 205 560]);
    add_block('simulink/Signal Routing/Bus Creator', [name '/state_bus'], 'Inputs', num2str(L.state.n), 'UseBusObject', 'on', ...
        'BusObject', 'MotmState', 'NonVirtualBus', 'on', 'Position', [300 40 305 560]);
    add_block('simulink/Ports & Subsystems/Model', [name '/controller'], 'ModelName', controller, 'Position', [380 250 500 330]);
    add_block('simulink/Signal Routing/Bus Selector', [name '/cmd_sel'], 'OutputSignals', strjoin(L.cmd.names(3:end), ','), ...
        'Position', [560 200 565 380]);
    add_block('simulink/Signal Routing/Mux', [name '/pack'], 'Inputs', num2str(L.cmd.n), 'Position', [640 40 645 560]);
    add_block('simulink/User-Defined Functions/MATLAB System', [name '/cmd_tx'], 'System', 'motm.CmdSend', ...
        'Position', [720 270 820 330]);
    add_block('simulink/Sinks/Stop Simulation', [name '/stop'], 'Position', [200 620 260 660]);
    add_block('simulink/Sinks/Terminator', [name '/unused_stop_out'], 'Position', [900 900 920 920]);   % placeholder removed below
    delete_block([name '/unused_stop_out']);

    add_line(name, 'state_rx/1', 'unpack/1');
    add_line(name, 'state_rx/2', 'stop/1');
    for i = 1:L.state.n
        h = add_line(name, sprintf('unpack/%d', i), sprintf('state_bus/%d', i)); set_param(h, 'Name', L.state.names{i});
    end
    add_line(name, 'state_bus/1', 'controller/1');
    add_line(name, 'controller/1', 'cmd_sel/1');
    add_line(name, 'unpack/1', 'pack/1');                 % version
    add_line(name, 'unpack/2', 'pack/2');                 % k  (echo)
    for i = 1:numel(L.cmd.names) - 2, add_line(name, sprintf('cmd_sel/%d', i), sprintf('pack/%d', i + 2)); end
    add_line(name, 'pack/1', 'cmd_tx/1');
    save_system(name, fullfile(here, [name '.slx']));
    close_system(name, 0);
    fprintf('built %s, controllers/k0_test, k_ref, k1_pid ... k5_smc .slx\n', fullfile(here, [name '.slx']));
end
