function motm_buses()
%MOTM_BUSES  Create the two Simulink bus objects of the controller interface in the base workspace (from the generated layout):
%     MotmState  all 31 state fields, scalar doubles, names = motm_interface_layout().state.names
%     MotmCmd    what a controller returns: v, omega, qd1..qd6   (version and k are added by the harness: the controller cannot get the echo wrong)
%   Every model of the harness (and every controller) calls this in its InitFcn.
    L = motm_interface_layout();
    assignin('base', 'MotmState', makeBus(L.state.names));
    assignin('base', 'MotmCmd', makeBus(L.cmd.names(3:end)));
end

function b = makeBus(names)
    els = repmat(Simulink.BusElement, 1, numel(names));
    for i = 1:numel(names)
        els(i) = Simulink.BusElement;
        els(i).Name = names{i}; els(i).DataType = 'double'; els(i).Dimensions = 1; els(i).Complexity = 'real';
    end
    b = Simulink.Bus; b.Elements = els;
end
