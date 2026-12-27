classdef StateReceive < matlab.System
%MOTM.STATERECEIVE  Harness input block: blocks until lockstep state k arrives on /motm/control_state.
%   outputs: state (31x1, layout order of motm_interface_layout) and done (1 = stop the simulation after this step).
%   Runs in interpreted execution (uses the MATLAB ROS 2 API); only for simulation, not for code generation.
    properties (Nontunable)
        FirstWaitS = 600      % how long to wait for the first state [s] (the sim is paused until a controller joins)
        PostEndSteps = 25     % steps to continue after the task ended (DONE/FAIL)
        MaxSteps = 100000
    end
    methods (Access = protected)
        function setupImpl(obj)
            L = motm.Link.instance();
            L.FirstWaitS = obj.FirstWaitS; L.PostEndSteps = obj.PostEndSteps; L.MaxSteps = obj.MaxSteps;
            L.connect();
        end
        function [s, done] = stepImpl(~)
            L = motm.Link.instance();
            [s, done] = L.waitState();
            s = double(s(:)); done = double(done);
        end
        function [o1, o2] = getOutputSizeImpl(~),     o1 = [31 1]; o2 = [1 1]; end
        function [o1, o2] = getOutputDataTypeImpl(~), o1 = 'double'; o2 = 'double'; end
        function [o1, o2] = isOutputComplexImpl(~),   o1 = false; o2 = false; end
        function [o1, o2] = isOutputFixedSizeImpl(~), o1 = true; o2 = true; end
        function icon = getIconImpl(~), icon = sprintf('Lockstep\nstate k (blocking)'); end
    end
    methods (Static, Access = protected)
        function flag = getSimulateUsingImpl()
            flag = 'Interpreted execution';
        end
    end
end
